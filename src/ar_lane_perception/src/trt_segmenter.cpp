#include "ar_lane_perception/trt_segmenter.hpp"

#include <NvInfer.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <set>
#include <stdexcept>
#include <vector>

namespace ar_lane_perception
{
namespace
{
class TrtLogger : public nvinfer1::ILogger
{
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {std::fprintf(stderr, "[TRT] %s\n", msg);}
  }
};

TrtLogger g_logger;

void check(cudaError_t e, const char * what)
{
  if (e != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(e));
  }
}

double now_ms()
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

TrtSegmenter::TrtSegmenter(const SegmenterConfig & cfg)
: cfg_(cfg)
{
  std::ifstream f(cfg.engine_path, std::ios::binary);
  if (!f) {throw std::runtime_error("엔진 파일을 열 수 없음: " + cfg.engine_path);}
  const std::vector<char> plan((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  runtime_.reset(nvinfer1::createInferRuntime(g_logger));
  engine_.reset(runtime_->deserializeCudaEngine(plan.data(), plan.size()));
  if (!engine_) {throw std::runtime_error("엔진을 읽지 못함: " + cfg.engine_path);}
  ctx_.reset(engine_->createExecutionContext());
  if (!ctx_) {throw std::runtime_error("실행 컨텍스트를 만들지 못함");}

  const PreprocessSpec & s = cfg.spec;
  const int hp = s.height + 2 * s.pad;
  // 엔진 계약 확인: 이름·방향·형식·크기
  auto expect = [&](const std::string & name, nvinfer1::TensorIOMode mode, std::vector<int64_t> shape) {
      const nvinfer1::Dims d = engine_->getTensorShape(name.c_str());
      bool ok = engine_->getTensorIOMode(name.c_str()) == mode &&
        engine_->getTensorDataType(name.c_str()) == nvinfer1::DataType::kFLOAT &&
        d.nbDims == static_cast<int>(shape.size());
      for (int i = 0; ok && i < d.nbDims; ++i) {ok = d.d[i] == shape[i];}
      if (!ok) {throw std::runtime_error("엔진 텐서가 설정과 다름: " + name);}
    };
  expect(cfg.input_tensor, nvinfer1::TensorIOMode::kINPUT, {1, 3, hp, s.width});
  expect(cfg.da_tensor, nvinfer1::TensorIOMode::kOUTPUT, {1, hp, s.width});
  expect(cfg.ll_tensor, nvinfer1::TensorIOMode::kOUTPUT, {1, hp, s.width});
  // 흰 가로선 출력: 엔진에 있으면 묶는다 (TensorRT 는 모든 출력에 주소가 있어야 enqueue 된다). 없으면 옛 엔진.
  // 없는 이름으로 묻지 않도록 엔진의 입출력 이름 목록에서 찾는다.
  auto in_engine = [&](const std::string & name) {
      for (int i = 0; i < engine_->getNbIOTensors() && !name.empty(); ++i) {
        if (name == engine_->getIOTensorName(i)) {return true;}
      }
      return false;
    };
  has_sl_ = in_engine(cfg.sl_tensor);
  if (has_sl_) {expect(cfg.sl_tensor, nvinfer1::TensorIOMode::kOUTPUT, {1, hp, s.width});}
  // 검출 출력: det_boxes 1xNx4, det_scores 1xNxC (N 은 앵커 수, C 는 클래스 수)
  has_det_ = in_engine(cfg.det_boxes_tensor) && in_engine(cfg.det_scores_tensor);
  if (has_det_) {
    const nvinfer1::Dims db = engine_->getTensorShape(cfg.det_boxes_tensor.c_str());
    const nvinfer1::Dims ds = engine_->getTensorShape(cfg.det_scores_tensor.c_str());
    if (db.nbDims != 3 || ds.nbDims != 3 || db.d[1] != ds.d[1] || db.d[1] <= 0 || ds.d[2] <= 0) {
      throw std::runtime_error("검출 출력 모양이 1xNx4 / 1xNxC 가 아님");
    }
    det_n_ = static_cast<int>(db.d[1]);
    det_c_ = static_cast<int>(ds.d[2]);
    expect(cfg.det_boxes_tensor, nvinfer1::TensorIOMode::kOUTPUT, {1, det_n_, 4});
    expect(cfg.det_scores_tensor, nvinfer1::TensorIOMode::kOUTPUT, {1, det_n_, det_c_});
  }

  const size_t n_img = static_cast<size_t>(s.width) * s.height;
  const size_t n_pad = static_cast<size_t>(s.width) * hp;
  check(cudaStreamCreate(&stream_), "cudaStreamCreate");
  check(cudaMallocHost(&h_in_, n_img * 3), "cudaMallocHost");
  check(cudaMallocHost(&h_da_, n_img), "cudaMallocHost");
  check(cudaMallocHost(&h_ll_, n_img), "cudaMallocHost");
  check(cudaMalloc(&d_in_, n_img * 3), "cudaMalloc");
  check(cudaMalloc(&d_da_, n_img), "cudaMalloc");
  check(cudaMalloc(&d_ll_, n_img), "cudaMalloc");
  check(cudaMalloc(&d_tensor_, 3 * n_pad * sizeof(float)), "cudaMalloc");
  check(cudaMalloc(&d_da_prob_, n_pad * sizeof(float)), "cudaMalloc");
  check(cudaMalloc(&d_ll_prob_, n_pad * sizeof(float)), "cudaMalloc");
  ctx_->setTensorAddress(cfg.input_tensor.c_str(), d_tensor_);
  ctx_->setTensorAddress(cfg.da_tensor.c_str(), d_da_prob_);
  ctx_->setTensorAddress(cfg.ll_tensor.c_str(), d_ll_prob_);
  std::set<std::string> bound = {cfg.da_tensor, cfg.ll_tensor};
  if (has_sl_) {
    check(cudaMallocHost(&h_sl_, n_img), "cudaMallocHost");
    check(cudaMalloc(&d_sl_, n_img), "cudaMalloc");
    check(cudaMalloc(&d_sl_prob_, n_pad * sizeof(float)), "cudaMalloc");
    ctx_->setTensorAddress(cfg.sl_tensor.c_str(), d_sl_prob_);
    bound.insert(cfg.sl_tensor);
  }
  if (has_det_) {
    const size_t nb = static_cast<size_t>(det_n_) * 4, ns = static_cast<size_t>(det_n_) * det_c_;
    check(cudaMalloc(&d_det_boxes_, nb * sizeof(float)), "cudaMalloc");
    check(cudaMalloc(&d_det_scores_, ns * sizeof(float)), "cudaMalloc");
    check(cudaMallocHost(&h_det_boxes_, nb * sizeof(float)), "cudaMallocHost");
    check(cudaMallocHost(&h_det_scores_, ns * sizeof(float)), "cudaMallocHost");
    ctx_->setTensorAddress(cfg.det_boxes_tensor.c_str(), d_det_boxes_);
    ctx_->setTensorAddress(cfg.det_scores_tensor.c_str(), d_det_scores_);
    bound.insert(cfg.det_boxes_tensor);
    bound.insert(cfg.det_scores_tensor);
  }
  // 설정에 없는 출력 (예: 검출 출력이 있는 새 엔진을 옛 설정으로): 버리는 버퍼에 묶어야 enqueue 된다
  for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
    const char * name = engine_->getIOTensorName(i);
    if (engine_->getTensorIOMode(name) != nvinfer1::TensorIOMode::kOUTPUT || bound.count(name)) {continue;}
    const nvinfer1::Dims d = engine_->getTensorShape(name);
    size_t n = 1;
    for (int k = 0; k < d.nbDims; ++k) {
      if (d.d[k] <= 0) {throw std::runtime_error(std::string("출력 크기가 정해지지 않음: ") + name);}
      n *= static_cast<size_t>(d.d[k]);
    }
    void * p = nullptr;
    check(cudaMalloc(&p, n * 4), "cudaMalloc");   // float32 기준 (half 면 남음)
    d_spare_.push_back(p);
    ctx_->setTensorAddress(name, p);
    std::fprintf(stderr, "[TrtSegmenter] 설정에 없는 엔진 출력 %s 는 버림\n", name);
  }
}

TrtSegmenter::~TrtSegmenter()
{
  ctx_.reset();
  engine_.reset();
  runtime_.reset();
  for (void * p : {static_cast<void *>(d_in_), static_cast<void *>(d_da_), static_cast<void *>(d_ll_),
      static_cast<void *>(d_sl_), static_cast<void *>(d_tensor_), static_cast<void *>(d_da_prob_),
      static_cast<void *>(d_ll_prob_), static_cast<void *>(d_sl_prob_), static_cast<void *>(d_det_boxes_),
      static_cast<void *>(d_det_scores_)})
  {
    if (p) {cudaFree(p);}
  }
  for (void * p : d_spare_) {cudaFree(p);}
  for (void * p : {static_cast<void *>(h_in_), static_cast<void *>(h_da_), static_cast<void *>(h_ll_),
      static_cast<void *>(h_sl_), static_cast<void *>(h_det_boxes_), static_cast<void *>(h_det_scores_)})
  {
    if (p) {cudaFreeHost(p);}
  }
  if (stream_) {cudaStreamDestroy(stream_);}
}

cv::Mat TrtSegmenter::input_buffer() const
{
  return cv::Mat(cfg_.spec.height, cfg_.spec.width, CV_8UC3, h_in_);
}

void TrtSegmenter::run(
  const cv::Mat & img, bool img_rgb, cv::Mat & da, cv::Mat & ll, bool profile, cv::Mat * sl,
  std::vector<Detection> * dets)
{
  const PreprocessSpec & s = cfg_.spec;
  if (img.cols != s.width || img.rows != s.height || img.type() != CV_8UC3) {
    throw std::runtime_error("입력 영상 크기·형식이 설정과 다름");
  }
  const size_t n_img = static_cast<size_t>(s.width) * s.height;
  if (img.data != h_in_) {
    cv::Mat buf = input_buffer();
    img.copyTo(buf);
  }
  double t = profile ? now_ms() : 0.0;
  auto lap = [&](double & slot) {
      if (!profile) {return;}
      check(cudaStreamSynchronize(stream_), "sync");
      const double n = now_ms();
      slot = n - t;
      t = n;
    };
  check(cudaMemcpyAsync(d_in_, h_in_, n_img * 3, cudaMemcpyHostToDevice, stream_), "upload");
  preprocess_gpu(d_in_, img_rgb, s, d_tensor_, stream_);
  lap(timing_.preprocess);
  if (!ctx_->enqueueV3(stream_)) {throw std::runtime_error("enqueueV3 실패");}
  lap(timing_.infer);
  postprocess_gpu(d_da_prob_, s.width, s.height, s.pad, cfg_.da_thresh, d_da_, stream_);
  postprocess_gpu(d_ll_prob_, s.width, s.height, s.pad, cfg_.ll_thresh, d_ll_, stream_);
  check(cudaMemcpyAsync(h_da_, d_da_, n_img, cudaMemcpyDeviceToHost, stream_), "download");
  check(cudaMemcpyAsync(h_ll_, d_ll_, n_img, cudaMemcpyDeviceToHost, stream_), "download");
  if (has_sl_ && sl) {
    postprocess_gpu(d_sl_prob_, s.width, s.height, s.pad, cfg_.sl_thresh, d_sl_, stream_);
    check(cudaMemcpyAsync(h_sl_, d_sl_, n_img, cudaMemcpyDeviceToHost, stream_), "download");
  }
  if (has_det_ && dets) {
    check(cudaMemcpyAsync(h_det_boxes_, d_det_boxes_, static_cast<size_t>(det_n_) * 4 * sizeof(float),
      cudaMemcpyDeviceToHost, stream_), "download");
    check(cudaMemcpyAsync(h_det_scores_, d_det_scores_, static_cast<size_t>(det_n_) * det_c_ * sizeof(float),
      cudaMemcpyDeviceToHost, stream_), "download");
  }
  check(cudaStreamSynchronize(stream_), "sync");
  if (dets) {
    if (has_det_) {
      *dets = decode_detections(h_det_boxes_, h_det_scores_, det_n_, det_c_, cfg_.det);
    } else {
      dets->clear();
    }
  }
  if (profile) {timing_.postprocess = now_ms() - t;}
  da = cv::Mat(s.height, s.width, CV_8U, h_da_).clone();
  ll = cv::Mat(s.height, s.width, CV_8U, h_ll_).clone();
  if (sl) {*sl = has_sl_ ? cv::Mat(s.height, s.width, CV_8U, h_sl_).clone() : cv::Mat();}
}

}  // namespace ar_lane_perception

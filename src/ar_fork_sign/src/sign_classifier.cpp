#include "ar_fork_sign/sign_classifier.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iterator>

#include <opencv2/imgproc.hpp>

#ifdef AR_FORK_SIGN_TRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#endif

namespace ar_fork_sign
{

cv::Mat preprocess(const cv::Mat & crop, bool rgb, int size)
{
  cv::Mat gray, small, out;
  cv::cvtColor(crop, gray, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
  cv::resize(gray, small, cv::Size(size, size), 0, 0, cv::INTER_AREA);
  cv::createCLAHE(2.0, cv::Size(4, 4))->apply(small, out);
  return out;
}

#ifdef AR_FORK_SIGN_TRT
namespace
{
class TrtLogger : public nvinfer1::ILogger
{
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity <= Severity::kWARNING) {std::fprintf(stderr, "[TRT fork_sign] %s\n", msg);}
  }
};
TrtLogger g_logger;
}  // namespace

// TensorRT 엔진 실행. 입력 "input" (N,1,S,S) float, 출력 "prob" (N,3) float. N 은 엔진 최적화 범위 안에서 나눠 돌린다
class TrtRunner
{
public:
  ~TrtRunner()
  {
    if (d_in_) {cudaFree(d_in_);}
    if (d_out_) {cudaFree(d_out_);}
    if (stream_) {cudaStreamDestroy(stream_);}
  }

  bool load(const std::string & path, int size)
  {
    std::ifstream f(path, std::ios::binary);
    if (!f) {return false;}
    const std::vector<char> plan((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    runtime_.reset(nvinfer1::createInferRuntime(g_logger));
    if (!runtime_) {return false;}
    engine_.reset(runtime_->deserializeCudaEngine(plan.data(), plan.size()));
    if (!engine_) {return false;}
    ctx_.reset(engine_->createExecutionContext());
    if (!ctx_) {return false;}
    if (engine_->getTensorIOMode("input") != nvinfer1::TensorIOMode::kINPUT ||
      engine_->getTensorIOMode("prob") != nvinfer1::TensorIOMode::kOUTPUT ||
      engine_->getTensorDataType("input") != nvinfer1::DataType::kFLOAT ||
      engine_->getTensorDataType("prob") != nvinfer1::DataType::kFLOAT)
    {
      return false;
    }
    const nvinfer1::Dims mx = engine_->getProfileShape("input", 0, nvinfer1::OptProfileSelector::kMAX);
    if (mx.nbDims != 4 || mx.d[1] != 1 || mx.d[2] != size || mx.d[3] != size) {return false;}
    max_n_ = static_cast<int>(mx.d[0]);
    size_ = size;
    if (cudaStreamCreate(&stream_) != cudaSuccess) {return false;}
    if (cudaMalloc(&d_in_, sizeof(float) * max_n_ * size_ * size_) != cudaSuccess) {return false;}
    if (cudaMalloc(&d_out_, sizeof(float) * max_n_ * 3) != cudaSuccess) {return false;}
    return ctx_->setTensorAddress("input", d_in_) && ctx_->setTensorAddress("prob", d_out_);
  }

  bool run(const std::vector<cv::Mat> & gray, std::vector<Probs> & out)
  {
    const int px = size_ * size_;
    for (size_t b = 0; b < gray.size(); b += static_cast<size_t>(max_n_)) {
      const int n = static_cast<int>(std::min(gray.size() - b, static_cast<size_t>(max_n_)));
      host_in_.resize(static_cast<size_t>(n) * px);
      for (int i = 0; i < n; ++i) {
        cv::Mat g = gray[b + i];
        if (g.rows != size_ || g.cols != size_) {cv::resize(g, g, cv::Size(size_, size_), 0, 0, cv::INTER_AREA);}
        cv::Mat f(size_, size_, CV_32F, host_in_.data() + static_cast<size_t>(i) * px);
        g.convertTo(f, CV_32F, 1.0 / 255.0);   // cv::dnn 경로의 blobFromImages(1/255) 와 같은 입력
      }
      host_out_.resize(static_cast<size_t>(n) * 3);
      if (!ctx_->setInputShape("input", nvinfer1::Dims4{n, 1, size_, size_})) {return false;}
      if (cudaMemcpyAsync(d_in_, host_in_.data(), sizeof(float) * n * px, cudaMemcpyHostToDevice, stream_) != cudaSuccess ||
        !ctx_->enqueueV3(stream_) ||
        cudaMemcpyAsync(host_out_.data(), d_out_, sizeof(float) * n * 3, cudaMemcpyDeviceToHost, stream_) != cudaSuccess ||
        cudaStreamSynchronize(stream_) != cudaSuccess)
      {
        return false;
      }
      for (int i = 0; i < n; ++i) {out.push_back(Probs{host_out_[3 * i], host_out_[3 * i + 1], host_out_[3 * i + 2]});}
    }
    return true;
  }

private:
  struct Del {template<class T> void operator()(T * p) const {delete p;}};
  std::unique_ptr<nvinfer1::IRuntime, Del> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, Del> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, Del> ctx_;
  cudaStream_t stream_ = nullptr;
  void * d_in_ = nullptr;
  void * d_out_ = nullptr;
  int max_n_ = 1, size_ = 96;
  std::vector<float> host_in_, host_out_;
};
#else
class TrtRunner {};
#endif

SignClassifier::SignClassifier() = default;
SignClassifier::~SignClassifier() = default;

std::string SignClassifier::backend() const
{
  return trt_ ? "TensorRT" : "cv::dnn CPU";
}

bool SignClassifier::load(const std::string & path, int input_size)
{
  loaded_ = false;
  trt_.reset();
  size_ = input_size;
  if (!std::ifstream(path).good()) {return false;}
  const bool engine = path.size() > 7 && path.compare(path.size() - 7, 7, ".engine") == 0;
  if (engine) {
#ifdef AR_FORK_SIGN_TRT
    auto r = std::make_unique<TrtRunner>();
    if (!r->load(path, size_)) {return false;}
    trt_ = std::move(r);
#else
    return false;   // TensorRT 없이 빌드됨
#endif
  } else {
    try {
      net_ = cv::dnn::readNetFromONNX(path);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    } catch (const cv::Exception &) {
      return false;
    }
    if (net_.empty()) {return false;}
  }
  // 시험 추론: 입력 크기·출력 모양(Nx3)이 맞는지 여기서 확인한다. 안 맞으면 첫 M7 프레임에서 예외로 노드가 죽는다.
  // 첫 추론 준비 시간도 여기서 쓴다
  loaded_ = true;
  const std::vector<cv::Mat> probe(2, cv::Mat(size_, size_, CV_8UC1, cv::Scalar(128)));
  if (classify(probe).size() != probe.size()) {
    loaded_ = false;
    trt_.reset();
  }
  return loaded_;
}

std::vector<Probs> SignClassifier::classify(const std::vector<cv::Mat> & gray)
{
  std::vector<Probs> out;
  if (!loaded_ || gray.empty()) {return out;}
#ifdef AR_FORK_SIGN_TRT
  if (trt_) {
    if (!trt_->run(gray, out)) {out.clear();}   // 호출한 쪽이 이 프레임을 통과 모드로 낸다
    return out;
  }
#endif
  try {
    const cv::Mat blob = cv::dnn::blobFromImages(gray, 1.0 / 255.0, cv::Size(size_, size_), cv::Scalar(), false, false, CV_32F);
    net_.setInput(blob);
    const cv::Mat raw = net_.forward();
    if (raw.total() != gray.size() * 3) {return out;}   // [A, B, 없음] 이 아닌 모델
    const cv::Mat prob = raw.reshape(1, static_cast<int>(gray.size()));   // N x 3
    for (int i = 0; i < prob.rows; ++i) {
      out.push_back(Probs{prob.at<float>(i, 0), prob.at<float>(i, 1), prob.at<float>(i, 2)});
    }
  } catch (const cv::Exception &) {
    out.clear();   // 호출한 쪽이 이 프레임을 통과 모드로 낸다
  }
  return out;
}

}  // namespace ar_fork_sign

import sys, os, json, time, numpy as np, cv2, torch
from argparse import Namespace
tlnp, wpath, data = sys.argv[1], sys.argv[2], sys.argv[3]
sys.path.insert(0, tlnp)
from model.model import TwinLiteNetPlus
m = TwinLiteNetPlus(Namespace(config="large"))
sd = torch.load(wpath, map_location="cpu", weights_only=True)
if isinstance(sd, dict) and 'state_dict' in sd: sd = sd['state_dict']
sd = {k.replace('module.', ''): v for k, v in sd.items()}
print(m.load_state_dict(sd, strict=True)); m.eval(); torch.set_num_threads(16)
meta = json.load(open(os.path.join(data, 'meta.json')))
os.makedirs(os.path.join(data, 'da'), exist_ok=True); os.makedirs(os.path.join(data, 'll'), exist_ok=True)
t0 = time.time()
for f in meta['frames']:
    img = cv2.imread(os.path.join(data, 'frames', f['file']))           # BGR 640x480
    crop = img[60:420]                                                   # 가운데 크롭 → 640x360 (16:9)
    x = cv2.copyMakeBorder(crop, 12, 12, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    x = cv2.cvtColor(x, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    with torch.no_grad():
        da, ll = m(torch.from_numpy(x.transpose(2, 0, 1)).unsqueeze(0))
    da = torch.softmax(da, 1)[0, 1, 12:-12].numpy(); ll = torch.softmax(ll, 1)[0, 1, 12:-12].numpy()
    cv2.imwrite(os.path.join(data, 'da', f['file']), ((da > 0.5) * 255).astype(np.uint8))
    cv2.imwrite(os.path.join(data, 'll', f['file']), ((ll > 0.5) * 255).astype(np.uint8))
print('done %d frames in %.1fs' % (len(meta['frames']), time.time() - t0))

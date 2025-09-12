# main.py
from __future__ import annotations
import traceback, hashlib
from typing import List, Optional, Dict, Any
from pathlib import Path
from datetime import datetime
import numpy as np
import json

from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

app = FastAPI(title="Mocap TimeSeries API")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# ===== Static files / pages =====
PUBLIC_DIR = Path(__file__).resolve().parent / "public"
app.mount("/static", StaticFiles(directory=str(PUBLIC_DIR)), name="static")

@app.get("/")
async def index():
    return FileResponse(PUBLIC_DIR / "index.html")

@app.get("/setup")
async def setup_page():
    return FileResponse(PUBLIC_DIR / "setup.html")

@app.get("/chat")
async def chat_page():
    return FileResponse(PUBLIC_DIR / "chat.html")

# Fallback: เผื่อหน้าเว็บเรียก style.css / logo.png ตรง ๆ (แก้ 404)
@app.get("/style.css")
async def style_css():
    p = PUBLIC_DIR / "style.css"
    if p.exists():
        return FileResponse(p, media_type="text/css")
    raise HTTPException(404, "style.css not found")

@app.get("/logo.png")
async def logo_png():
    p = PUBLIC_DIR / "logo.png"
    if p.exists():
        return FileResponse(p, media_type="image/png")
    raise HTTPException(404, "logo.png not found")


# ===== Model loading =====
MODEL = None
MODEL_LOAD_ERROR = None

def _load_class_names() -> list[str] | None:
    base = Path(__file__).resolve().parent
    candidates = [
        base / 'rollback.json',
        base.parent / 'rollback.json',
        base.parent / 'asset' / 'model' / 'rollback.json',
        base / 'classes.json',
    ]
    for f in candidates:
        if f.exists():
            try:
                obj = json.loads(f.read_text(encoding='utf-8'))
                if isinstance(obj, dict):
                    items = sorted(((int(k), v) for k, v in obj.items()), key=lambda x: x[0])
                    return [str(v) for _, v in items]
                if isinstance(obj, list):
                    return [str(x) for x in obj]
            except Exception:
                pass
    return None

def _find_weights() -> Path:
    base = Path(__file__).resolve().parent
    candidates = [
        base / "model_96.pt",
        base / "asset" / "model" / "model_96.pt",
        base.parent / "asset" / "model" / "model_96.pt",
    ]
    for p in candidates:
        if p.exists():
            return p
    tried = "\n - ".join(str(p) for p in candidates)
    raise FileNotFoundError(
        "ไม่พบไฟล์น้ำหนักโมเดล model_96.pt ในตำแหน่งที่ลองหา:\n - " + tried +
        "\nกรุณาย้ายไฟล์ไปตำแหน่งใดตำแหนึ่งด้านบน หรือเพิ่มพาธจริงลงใน _find_weights()."
    )

@app.on_event("startup")
async def load_model_on_startup():
    global MODEL, MODEL_LOAD_ERROR
    try:
        from model_wrapper import TimeSeriesModel

        weights_path = _find_weights()
        print(f"[INFO] Using weights: {weights_path}")

        MODEL = TimeSeriesModel(
            weights_path=str(weights_path),
            input_shape=(48, 28),
            class_names=_load_class_names() or None,
            n_classes=51,
            strict=True,
        )

        print("[INFO] Model loaded OK")
    except Exception:
        MODEL = None
        MODEL_LOAD_ERROR = traceback.format_exc()
        print("[ERROR] Failed to load model:\n", MODEL_LOAD_ERROR)

@app.get("/why_failed")
async def why_failed():
    return {"model_load_error": MODEL_LOAD_ERROR}


# ===== Schemas =====
class PredictRequest(BaseModel):
    features: List[List[float]]   # (N, 28) — N จะถูก resize เป็น 48 ใน wrapper

class PredictResponse(BaseModel):
    pred_index: int
    pred_label: str
    probs: List[float]
    classes: List[str]


# ===== Health =====
@app.get("/health")
async def health():
    return {"status": "ok"}


# ===== Latest prediction store =====
LAST_PRED: Optional[Dict[str, Any]] = None
LAST_TS: Optional[str] = None

@app.get("/latest")
async def latest():
    """
    ให้หน้า chat.html มาเรียกเพื่อนำผลล่าสุดไปแสดง
    """
    if LAST_PRED is None:
        return {"status": "ok", "data": None}
    return {"status": "ok", "data": {**LAST_PRED, "ts": LAST_TS}}

def _save_latest(out: Dict[str, Any]) -> None:
    global LAST_PRED, LAST_TS
    LAST_PRED = {
        "pred_index": int(out.get("pred_index")),
        "pred_label": str(out.get("pred_label")),
        "probs": [float(x) for x in out.get("probs", [])],
        "classes": [str(c) for c in out.get("classes", [])],
    }
    LAST_TS = datetime.utcnow().isoformat() + "Z"


# ===== Predict endpoints =====
@app.post("/predict", response_model=PredictResponse)
async def predict(req: PredictRequest):
    """
    รับ features (N, 28) -> ส่งเข้า MODEL -> คืนผล
    และบันทึกผลล่าสุดลง LAST_PRED ให้หน้าเว็บไปดึง
    """
    if MODEL is None:
        raise HTTPException(500, "Model not loaded. See /why_failed.")

    # ตรวจรูปทรงอินพุตให้ชัดเจน
    try:
        feats = np.array(req.features, dtype=np.float32)
        if feats.ndim != 2:
            raise ValueError(f"features must be 2D, got {feats.ndim}D")
        if feats.shape[1] != MODEL.input_shape[1]:
            raise ValueError(f"features must have {MODEL.input_shape[1]} columns, got {feats.shape[1]}")
    except Exception as e:
        raise HTTPException(400, f"invalid features: {e}")

    try:
        out = MODEL.predict_one(feats)  # dict: pred_index, pred_label, probs, classes
    except Exception as e:
        raise HTTPException(400, f"predict failed: {e}")

    _save_latest(out)
    return PredictResponse(
        pred_index=int(out.get("pred_index")),
        pred_label=str(out.get("pred_label")),
        probs=[float(x) for x in out.get("probs", [])],
        classes=[str(c) for c in out.get("classes", [])],
    )


# ===== Chat (ทดสอบด้วยข้อความ) =====
class ChatRequest(BaseModel):
    text: str = Field(..., description="ข้อความผู้ใช้")
    meta: Optional[Dict[str, Any]] = None

class ChatResponse(BaseModel):
    reply: str
    pred_index: Optional[int] = None
    pred_label: Optional[str] = None
    probs: Optional[List[float]] = None
    classes: Optional[List[str]] = None

def pseudo_text_to_features(text: str, T=121, F=21) -> np.ndarray:
    h = int(hashlib.sha256(text.encode("utf-8")).hexdigest(), 16) % (2**32)
    rng = np.random.RandomState(h)
    return rng.uniform(0, 1, size=(T, F)).astype(np.float32)

@app.post("/chat", response_model=ChatResponse)
async def chat(req: ChatRequest):
    if MODEL is None:
        raise HTTPException(500, "Model not loaded. See /why_failed.")

    T, F = MODEL.input_shape
    feats = pseudo_text_to_features(req.text, T=T, F=F)

    try:
        out = MODEL.predict_one(feats)
    except Exception as e:
        raise HTTPException(400, f"predict failed: {e}")

    _save_latest(out)

    reply = f'รับข้อความแล้ว: “{req.text}”'
    return ChatResponse(
        reply=reply,
        pred_index=int(out.get("pred_index")),
        pred_label=str(out.get("pred_label")),
        probs=[float(x) for x in out.get("probs", [])],
        classes=[str(c) for c in out.get("classes", [])],
    )

# main.py
from __future__ import annotations
import traceback, hashlib
from typing import List, Optional, Dict, Any
from pathlib import Path
import numpy as np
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


MODEL = None
MODEL_LOAD_ERROR = None

def _find_weights() -> Path:
    """
    ค้นหาไฟล์ model_96.pt จากตำแหน่งที่น่าจะเป็นไปได้
    ปรับ/เพิ่มตำแหน่งได้ตามจริงของโปรเจ็กต์
    """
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
        "\nกรุณาย้ายไฟล์ไปตำแหน่งใดตำแหน่งหนึ่งด้านบน หรือเพิ่มพาธจริงลงใน _find_weights()."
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



class PredictRequest(BaseModel):
    features: List[List[float]]   

class PredictResponse(BaseModel):
    pred_index: int
    pred_label: str
    probs: List[float]
    classes: List[str]


@app.get("/health")
async def health():
    return {"status": "ok"}

@app.post("/predict", response_model=PredictResponse)
async def predict(req: PredictRequest):
    if MODEL is None:
        raise HTTPException(500, "Model not loaded. See /why_failed.")
    try:
        return MODEL.predict_one(req.features)
    except Exception as e:
        raise HTTPException(400, str(e))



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
    feats = pseudo_text_to_features(req.text, T=MODEL.input_shape[0], F=MODEL.input_shape[1])
    try:
        out = MODEL.predict_one(feats)
    except Exception as e:
        raise HTTPException(400, f"predict failed: {e}")

    reply = f'รับข้อความแล้ว: “{req.text}” → คาดว่าเป็นคลาส: {out["pred_label"]}'
    return ChatResponse(
        reply=reply,
        pred_index=out.get("pred_index"),
        pred_label=out.get("pred_label"),
        probs=out.get("probs"),
        classes=out.get("classes"),
    )

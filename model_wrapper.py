# model_wrapper.py
import sys, pickle
from pathlib import Path
from typing import Optional, List, Tuple, Dict, Any

import numpy as np
import torch
import torch.nn.functional as F
from torch.serialization import add_safe_globals

from model import CNNTimeSeriesClassifier 

class TimeSeriesModel:
    def __init__(
        self,
        weights_path: str,
        classes_path: Optional[str] = None,
        input_shape: Tuple[int, int] = (121, 21),
        n_classes: Optional[int] = None,
        class_names: Optional[List[str]] = None,
        device: Optional[str] = None,
        strict: bool = True,
    ):
        self.device = torch.device(device) if device else torch.device(
            "cuda" if torch.cuda.is_available() else "cpu"
        )
        self.input_shape = input_shape
        self.strict = strict
        self.class_names: Optional[List[str]] = None

        sd = self._load_state_dict(weights_path)

        n_classes = self._resolve_classes(classes_path, n_classes, class_names, sd)

        self.model = CNNTimeSeriesClassifier(input_shape=input_shape, n_classes=n_classes)
        self.model.load_state_dict(sd, strict=self.strict)
        self.model.to(self.device)
        self.model.eval()

    def _load_state_dict(self, weights_path: str) -> Dict[str, torch.Tensor]:
        add_safe_globals([CNNTimeSeriesClassifier])
        import types
        main_mod = sys.modules.get("__main__")
        if main_mod is None:
            main_mod = types.ModuleType("__main__")
            sys.modules["__main__"] = main_mod
        setattr(main_mod, "CNNTimeSeriesClassifier", CNNTimeSeriesClassifier)

        state = None
        errors = []

    
        try:
            state = torch.load(weights_path, map_location="cpu", weights_only=True)
        except Exception as e:
            errors.append(f"[weights_only=True] {e!r}")

        if state is None:
            try:
                state = torch.load(weights_path, map_location="cpu", weights_only=False)
            except Exception as e:
                errors.append(f"[weights_only=False] {e!r}")

        if state is None:
            raise RuntimeError("ไม่สามารถโหลด checkpoint ได้:\n" + "\n".join(errors))

        if isinstance(state, dict) and "model_state_dict" in state and isinstance(state["model_state_dict"], dict):
            sd = state["model_state_dict"]
        elif isinstance(state, dict) and "state_dict" in state and isinstance(state["state_dict"], dict):
            sd = state["state_dict"]
        elif isinstance(state, dict) and all(isinstance(v, torch.Tensor) for v in state.values()):
            sd = state
        elif hasattr(state, "state_dict"):
            sd = state.state_dict()
        else:
            raise ValueError("Unsupported checkpoint format: ไม่พบ state_dict ที่ใช้งานได้")

        return sd

    def _resolve_classes(
        self,
        classes_path: Optional[str],
        n_classes: Optional[int],
        class_names: Optional[List[str]],
        sd: Dict[str, Any],
    ) -> int:
        if classes_path and Path(classes_path).exists():
            with open(classes_path, "rb") as f:
                enc = pickle.load(f)
            self.class_names = list(enc.classes_) if hasattr(enc, "classes_") else list(enc)
            return len(self.class_names)

        if class_names is not None:
            self.class_names = list(class_names)
            return len(self.class_names)

        if n_classes is not None:
            self.class_names = None
            return int(n_classes)

        for last_key in ("fc2.weight", "classifier.weight", "output.weight"):
            for k, v in sd.items():
                if isinstance(v, torch.Tensor) and k.endswith(last_key):
                    return int(v.shape[0])

        raise ValueError("ต้องกำหนด n_classes หรือส่ง classes_path/class_names")

    def _resize_sequence(self, seq: np.ndarray) -> np.ndarray:
        T, F = self.input_shape
        if seq.ndim != 2:
            raise ValueError("features ต้องมี shape (N, F)")
        if seq.shape[1] != F:
            raise ValueError(f"จำนวน features ({seq.shape[1]}) ไม่ตรงกับโมเดล ({F})")
        N = seq.shape[0]
        if N == T:
            return seq.astype(np.float32)
        if N > T:
            idx = np.linspace(0, N - 1, T, dtype=int)
            return seq[idx].astype(np.float32)
        out = np.zeros((T, F), dtype=np.float32)
        out[:N] = seq.astype(np.float32)
        return out

    @torch.no_grad()
    def predict_one(self, features: List[List[float]] | np.ndarray) -> Dict[str, Any]:
        arr = np.asarray(features, dtype=np.float32)
        arr = self._resize_sequence(arr)
        x = torch.from_numpy(arr).unsqueeze(0).to(self.device)
        logits = self.model(x)
        probs = F.softmax(logits, dim=-1).cpu().numpy()[0].tolist()
        pred_idx = int(np.argmax(probs))
        classes = self.class_names if self.class_names else [str(i) for i in range(len(probs))]
        pred_label = classes[pred_idx]
        return {
            "pred_index": pred_idx,
            "pred_label": pred_label,
            "probs": probs,
            "classes": classes,
        }

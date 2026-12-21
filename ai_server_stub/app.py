import json
import os
import time
import uuid
from typing import Any, Dict, List, Optional

from fastapi import FastAPI, File, Form, Header, HTTPException, Request, UploadFile
from fastapi.responses import JSONResponse, PlainTextResponse

START_TIME = time.monotonic()
VALID_MODES = {"ok", "low_confidence", "not_found", "slow", "down", "garbage"}

API_KEY_ENV = os.getenv("AI_STUB_API_KEY", "").strip()
STUB_MODE = os.getenv("AI_STUB_MODE", "ok").strip().lower()
if STUB_MODE not in VALID_MODES:
    STUB_MODE = "ok"
SLOW_DELAY_SEC = float(os.getenv("AI_STUB_SLOW_DELAY_SEC", "10.0"))

app = FastAPI(title="AMR-IX1 AI Server Stub", version="1.0.0")


def _error_response(status_code: int, code: str, message: str) -> JSONResponse:
    return JSONResponse(
        status_code=status_code,
        content={"error": {"code": code, "message": message}},
    )


def _check_api_key(x_api_key: Optional[str]) -> Optional[JSONResponse]:
    if not API_KEY_ENV:
        return None
    if not x_api_key or x_api_key != API_KEY_ENV:
        return _error_response(401, "UNAUTHORIZED", "Invalid or missing X-API-Key header.")
    return None


def _parse_meta(meta_raw: Optional[str]) -> Dict[str, Any]:
    if not meta_raw:
        return {}
    try:
        parsed = json.loads(meta_raw)
        return parsed if isinstance(parsed, dict) else {}
    except Exception:
        return {}


@app.get("/health")
async def health() -> JSONResponse:
    mode = os.getenv("AI_STUB_MODE", STUB_MODE).strip().lower()
    if mode == "down":
        return _error_response(503, "MODEL_NOT_LOADED", "Stub is in down mode.")
    return JSONResponse(
        content={
            "status": "ok",
            "uptime_s": round(time.monotonic() - START_TIME, 2),
            "mode": mode,
            "models": {
                "ppe": {"loaded": True, "version": "1.0.0-stub"},
                "leak": {"loaded": True, "version": "0.3.1-stub"},
                "gauge": {"loaded": True, "version": "0.2.0-stub"},
            },
        }
    )


@app.post("/v1/analyze/patrol")
async def analyze_patrol(
    request: Request,
    meta: Optional[str] = Form(default=None),
    image: Optional[UploadFile] = File(default=None),
    x_api_key: Optional[str] = Header(default=None, alias="X-API-Key"),
):
    auth_err = _check_api_key(x_api_key)
    if auth_err is not None:
        return auth_err

    mode = os.getenv("AI_STUB_MODE", STUB_MODE).strip().lower()
    meta_obj = _parse_meta(meta)
    req_id = str(meta_obj.get("request_id") or uuid.uuid4().hex[:12])

    if mode == "down":
        return _error_response(503, "MODEL_NOT_LOADED", "AI server stub is down.")
    if mode == "slow":
        time.sleep(SLOW_DELAY_SEC)
    if mode == "garbage":
        return PlainTextResponse(content="{not-valid-json", status_code=200)

    _ = await image.read() if image is not None else b""

    if mode == "low_confidence":
        ppe_people = [
            {
                "bbox": [120, 80, 260, 470],
                "conf": 0.31,
                "helmet": None,
                "vest": None,
                "compliant": True,
            }
        ]
        violation = False
        leak_detected = False
        leak_regions: List[Dict[str, Any]] = []
    elif mode == "not_found":
        ppe_people = []
        violation = False
        leak_detected = False
        leak_regions = []
    else:
        ppe_people = [
            {
                "bbox": [120, 80, 260, 470],
                "conf": 0.91,
                "helmet": True,
                "vest": False,
                "compliant": False,
            }
        ]
        violation = True
        leak_detected = True
        leak_regions = [{"bbox": [200, 300, 420, 450], "conf": 0.82, "type": "oil"}]

    return JSONResponse(
        content={
            "v": 1,
            "request_id": req_id,
            "model_versions": {"ppe": "1.0.0-stub", "leak": "0.3.1-stub"},
            "inference_ms": 120 if mode != "slow" else int(SLOW_DELAY_SEC * 1000),
            "image_size": [640, 480],
            "ppe": {"people": ppe_people, "violation": violation},
            "leak": {"detected": leak_detected, "regions": leak_regions},
            "evidence": {"saved": False, "path": ""},
        }
    )


@app.post("/v1/read/gauge")
async def read_gauge(
    meta: Optional[str] = Form(default=None),
    images: List[UploadFile] = File(default=[]),
    x_api_key: Optional[str] = Header(default=None, alias="X-API-Key"),
):
    auth_err = _check_api_key(x_api_key)
    if auth_err is not None:
        return auth_err

    mode = os.getenv("AI_STUB_MODE", STUB_MODE).strip().lower()
    meta_obj = _parse_meta(meta)
    req_id = str(meta_obj.get("request_id") or uuid.uuid4().hex[:12])
    gauge_meta = meta_obj.get("gauge") if isinstance(meta_obj.get("gauge"), dict) else {}
    min_val = float(gauge_meta.get("min_value", 0.0))
    max_val = float(gauge_meta.get("max_value", 10.0))
    unit = str(gauge_meta.get("unit", "bar"))

    if mode == "down":
        return _error_response(503, "MODEL_NOT_LOADED", "AI server stub is down.")
    if mode == "slow":
        time.sleep(SLOW_DELAY_SEC)
    if mode == "garbage":
        return PlainTextResponse(content="GARBAGE_PAYLOAD", status_code=200)

    for img in images:
        _ = await img.read()

    mid_val = round((min_val + max_val) * 0.5, 2)
    if mode == "low_confidence":
        status = "low_confidence"
        conf = 0.35
        value = mid_val
        gauge_bbox = [360, 190, 740, 570]
        quality = "blurry"
    elif mode == "not_found":
        status = "not_found"
        conf = 0.0
        value = None
        gauge_bbox = None
        quality = "ok"
    else:
        status = "ok"
        conf = 0.94
        value = mid_val
        gauge_bbox = [410, 210, 790, 590]
        quality = "ok"

    return JSONResponse(
        content={
            "v": 1,
            "request_id": req_id,
            "status": status,
            "value": value,
            "unit": unit,
            "confidence": conf,
            "needle_angle_deg": 0.0,
            "gauge_bbox": gauge_bbox,
            "image_size": [1280, 720],
            "per_image": [{"value": value, "conf": conf} for _ in range(max(1, len(images)))],
            "image_quality": quality,
            "model_versions": {"gauge": "0.2.0-stub"},
            "inference_ms": 210 if mode != "slow" else int(SLOW_DELAY_SEC * 1000),
        }
    )

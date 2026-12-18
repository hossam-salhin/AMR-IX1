# AMR-IX1 AI Server Stub

Stand-in FastAPI server implementing the AMR-IX1 AI HTTP API v1 contract (`docs/interfaces.md`) for simulation and fault testing.

## Endpoints
- `GET /health`
- `POST /v1/analyze/patrol` (`multipart/form-data`: `meta`, `image`, header `X-API-Key`)
- `POST /v1/read/gauge` (`multipart/form-data`: `meta`, `images`, header `X-API-Key`)

## Environment Variables
- `AI_STUB_MODE`: `ok` | `low_confidence` | `not_found` | `slow` | `down` | `garbage` (default: `ok`)
- `AI_STUB_API_KEY`: optional required `X-API-Key` value (empty disables auth check)
- `AI_STUB_SLOW_DELAY_SEC`: sleep duration in `slow` mode (default: `10.0`)

## Run Locally
```bash
uvicorn app:app --host 0.0.0.0 --port 8000

```
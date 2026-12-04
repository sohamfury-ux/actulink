"""REST API for test results. Run: uvicorn services.testdata.api:app --port 8000"""
import csv
import io
from typing import Dict, List, Literal, Optional

from fastapi import FastAPI, HTTPException
from fastapi.responses import PlainTextResponse
from pydantic import BaseModel, Field

from .store import Store


class ResultIn(BaseModel):
    serial: str = Field(..., min_length=1)
    kind: Literal["dyno", "eol"]
    passed: bool
    station: str = ""
    model: str = ""
    firmware: str = ""
    metrics: Dict[str, float] = {}
    samples: List[Dict[str, float]] = []


def create_app(store: Optional[Store] = None) -> FastAPI:
    store = store or Store()
    app = FastAPI(title="Actuator test data service", version="0.1.0")

    @app.get("/health")
    def health():
        return {"status": "ok"}

    @app.post("/results", status_code=201)
    def submit(r: ResultIn):
        rid = store.add_result(r.serial, r.kind, r.passed, r.metrics, r.station, r.model, r.firmware, r.samples)
        return {"id": rid}

    @app.get("/results")
    def list_results(kind: Optional[Literal["dyno", "eol"]] = None, passed: Optional[bool] = None, limit: int = 100):
        return store.results(kind, passed, limit)

    @app.get("/units/{serial}")
    def unit(serial: str):
        found = store.unit(serial)
        if found is None:
            raise HTTPException(404, f"unknown serial {serial}")
        return found

    @app.get("/export.csv", response_class=PlainTextResponse)
    def export():
        rows = list(store.export_rows())
        columns = list(dict.fromkeys(k for row in rows for k in row))
        buf = io.StringIO()
        writer = csv.DictWriter(buf, columns)
        writer.writeheader()
        writer.writerows(rows)
        return PlainTextResponse(buf.getvalue(), media_type="text/csv")

    return app


app = create_app()

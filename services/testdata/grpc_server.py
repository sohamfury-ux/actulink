"""gRPC API for test results (same store as the REST API). Run: python -m services.testdata.grpc_server"""
import os
import sys
from concurrent import futures

import grpc

from .store import Store

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
protos, services = grpc.protos_and_services("testdata.proto")  # compiled at import, no generated files


class TestDataServicer(services.TestDataServicer):
    def __init__(self, store: Store):
        self.store = store

    def SubmitResult(self, request, context):
        if request.kind not in ("dyno", "eol") or not request.serial:
            context.abort(grpc.StatusCode.INVALID_ARGUMENT, "serial required; kind must be 'dyno' or 'eol'")
        rid = self.store.add_result(request.serial, request.kind, request.passed, dict(request.metrics),
                                    request.station, request.model, request.firmware)
        return protos.SubmitReply(id=rid)

    def GetUnit(self, request, context):
        unit = self.store.unit(request.serial)
        if unit is None:
            context.abort(grpc.StatusCode.NOT_FOUND, f"unknown serial {request.serial}")
        records = [protos.ResultRecord(id=r["id"], kind=r["kind"], passed=r["passed"], station=r["station"],
                                       metrics=r["metrics"], created=r["created"]) for r in unit["results"]]
        return protos.Unit(serial=unit["serial"], model=unit["model"], firmware=unit["firmware"], results=records)


def serve(port: int = 50051, store: Store = None):
    server = grpc.server(futures.ThreadPoolExecutor(max_workers=8))
    services.add_TestDataServicer_to_server(TestDataServicer(store or Store()), server)
    bound = server.add_insecure_port(f"[::]:{port}")
    server.start()
    return server, bound


if __name__ == "__main__":
    srv, p = serve(int(os.environ.get("GRPC_PORT", "50051")))
    print(f"gRPC test data service on :{p}")
    srv.wait_for_termination()

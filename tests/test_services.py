import pytest
from fastapi.testclient import TestClient

from services.testdata.api import create_app
from services.testdata.store import Store


@pytest.fixture
def store():
    return Store(":memory:")


def test_rest_results_per_serial(store):
    client = TestClient(create_app(store))
    r = client.post("/results", json={"serial": "SN-1", "kind": "eol", "passed": True, "firmware": "1.0.0",
                                      "metrics": {"overshoot_pct": 3.2}, "samples": [{"t": 0.0, "position": 0.1}]})
    assert r.status_code == 201
    client.post("/results", json={"serial": "SN-1", "kind": "dyno", "passed": False, "metrics": {"damping": 0.2}})
    assert client.post("/results", json={"serial": "SN-1", "kind": "bogus", "passed": True}).status_code == 422

    unit = client.get("/units/SN-1").json()
    assert [x["kind"] for x in unit["results"]] == ["eol", "dyno"]
    assert unit["results"][0]["samples"] == [{"t": 0.0, "position": 0.1}]
    assert client.get("/units/NOPE").status_code == 404
    assert len(client.get("/results", params={"passed": False}).json()) == 1

    csv_text = client.get("/export.csv").text.splitlines()
    assert csv_text[0].startswith("id,serial,model,firmware,kind")
    assert len(csv_text) == 3


def test_grpc_roundtrip(store):
    pytest.importorskip("grpc_tools")
    import grpc

    from services.testdata.grpc_server import protos, serve, services

    server, port = serve(0, store)
    try:
        with grpc.insecure_channel(f"localhost:{port}") as ch:
            stub = services.TestDataStub(ch)
            rid = stub.SubmitResult(protos.Result(serial="SN-2", kind="eol", passed=True, metrics={"x": 1.5})).id
            unit = stub.GetUnit(protos.UnitQuery(serial="SN-2"))
            assert unit.results[0].id == rid and unit.results[0].metrics["x"] == 1.5
            with pytest.raises(grpc.RpcError) as e:
                stub.GetUnit(protos.UnitQuery(serial="missing"))
            assert e.value.code() == grpc.StatusCode.NOT_FOUND
    finally:
        server.stop(None)


def test_console_api():
    from tools.console.app import app

    client = TestClient(app)
    devices = client.get("/api/actuators").json()
    assert len(devices) == 3
    assert client.post("/api/actuators/1/enable", json={"on": True}).json() == {"enabled": True}
    assert client.post("/api/actuators/1/command", json={"mode": "VELOCITY", "setpoint": 1.0}).json()["mode"] == 2
    assert client.post("/api/actuators/1/command", json={"mode": "FLY"}).status_code == 422
    assert client.put("/api/actuators/1/params", json={"POS_KP": 15.0}).json() == {"POS_KP": 15.0}
    assert client.get("/api/actuators/9/state").status_code == 504
    step = client.post("/api/actuators/2/step", json={"amplitude": 0.5, "duration": 0.6}).json()
    assert step["metrics"]["steady_state_error"] < 0.05
    image = bytes([1, 2, 3]) + b"x" * 200
    assert client.post("/api/actuators/3/firmware", content=image).json() == {"firmware": "1.2.3"}
    assert {d["node"] for d in client.get("/api/diagnostics").json()["devices"]} == {1, 2, 3}
    with client.websocket_connect("/ws/1") as ws:
        assert "position" in ws.receive_json()


def test_test_station_eol(tmp_path, capsys):
    from tools.test_station import main

    assert main(["--iface", "sim:1", "--suite", "eol", "--out", str(tmp_path), "--timeout", "1"]) == 0
    assert "SIM-0001" in capsys.readouterr().out
    log = next(tmp_path.glob("SIM-0001_eol_*.csv")).read_text().splitlines()
    assert log[0] == "t,position,velocity,torque,temperature" and len(log) > 50

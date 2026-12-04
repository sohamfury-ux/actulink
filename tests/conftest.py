import os

os.environ.setdefault("ACTULINK_DB", ":memory:")  # module-level apps must not create files during tests
os.environ.setdefault("ACTULINK_TIMEOUT", "1.0")

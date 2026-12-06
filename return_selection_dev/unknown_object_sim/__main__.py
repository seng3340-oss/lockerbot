"""Run the unknown-object experiment in an offline process."""

import os

# Avoid nested worker pools for the small depth/fusion batches. Keep user overrides.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

from .experiment import main

if __name__ == "__main__":
    raise SystemExit(main())

"""Reuse the existing restricted exporter for the exact dated student checkpoint.

Export is optional and creates a new directory. Deployment uses the published,
already tested ONNX, not a newly exported file. See the dated model document.
"""
import importlib.util
from pathlib import Path

SOURCE = Path(__file__).resolve().with_name('export_verified_drone.py')
SPEC = importlib.util.spec_from_file_location('existing_restricted_exporter', SOURCE)
EXPORTER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(EXPORTER)
EXPORTER.PT_SHA = '7a7b10951f1fa5b2669df86d5d91c66bd76120246663c4aac960616934a8317f'

if __name__ == '__main__':
    EXPORTER.main()

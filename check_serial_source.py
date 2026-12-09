#!/usr/bin/env python3
"""Verify the installed source matches the captured v10 serial driver; no device access."""
import hashlib, importlib.util, pathlib, sys
EXPECTED = "2eb233650a67ad9eadd95b3c61440c54caa0f82ba641a20fcb29800959edc01a"
def main():
    try:
        spec = importlib.util.find_spec('twolink_control.serial_interface')
        if not spec or not spec.origin:
            raise RuntimeError('serial_interface module not found')
        path = pathlib.Path(spec.origin)
        got = hashlib.sha256(path.read_bytes()).hexdigest()
        print(f'Installed serial source: {path}\nSHA256: {got}')
        if got != EXPECTED:
            raise RuntimeError('Source differs from captured v10; use original serial mode and send current source.')
        print('Source matches captured v10. This does not verify firmware or hardware.')
        return 0
    except Exception as exc:
        print(f'Compatibility check failed: {exc}', file=sys.stderr)
        return 1
if __name__ == '__main__':
    sys.exit(main())

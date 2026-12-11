"""Local, allowlisted Aria recording stream coverage in DEVICE_TIME only.

Exports no samples, path, serial number, images, audio, coordinates or biometrics.
Coverage means overlap with first/last timestamps, not continuous availability.
"""
import argparse
import json
from pathlib import Path


def export(provider, stream_ids, *, start_ns, end_ns, time_domain, authorized=False):
    if authorized is not True:
        raise PermissionError("explicit local recording authorization required")
    if (type(start_ns) is not int or type(end_ns) is not int or
            not 0 <= start_ns <= end_ns):
        raise ValueError("invalid device-time interval")
    if not stream_ids or len(stream_ids) > 32 or len(set(stream_ids)) != len(stream_ids):
        raise ValueError("explicit unique allowlist required")
    available = {str(s): s for s in provider.get_all_streams()}
    rows = []
    for name in sorted(stream_ids):
        if not isinstance(name, str) or not name:
            raise ValueError("invalid stream ID")
        stream = available.get(name)
        row = {"stream_id": name, "status": "unavailable"}
        if stream is not None and provider.get_num_data(stream) > 0:
            try:
                a = provider.get_first_time_ns(stream, time_domain)
                b = provider.get_last_time_ns(stream, time_domain)
            except (RuntimeError, ValueError):
                row["status"] = "timestamp_unavailable"
            else:
                if not 0 <= a <= b:
                    row["status"] = "timestamp_unavailable"
                elif max(a, start_ns) <= min(b, end_ns):
                    row.update(status="overlap", first_ns=max(a, start_ns),
                               last_ns=min(b, end_ns))
                else:
                    row["status"] = "outside_interval"
        rows.append(row)
    return {"schema_version": 1, "time_domain": "DEVICE_TIME",
            "interval_ns": [start_ns, end_ns], "streams": rows,
            "raw_media_included": False,
            "limitations": "Stream coverage only; no sample counts within interval or cross-device alignment."}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording", type=Path)
    p.add_argument("--stream", action="append", required=True)
    p.add_argument("--start-ns", type=int, required=True)
    p.add_argument("--end-ns", type=int, required=True)
    p.add_argument("--authorized", action="store_true")
    args = p.parse_args()
    if not args.authorized:
        p.error("--authorized is required")
    from projectaria_tools.core import data_provider
    from projectaria_tools.core.sensor_data import TimeDomain
    provider = data_provider.create_vrs_data_provider(str(args.recording))
    if provider is None:
        raise RuntimeError("could not open recording")
    print(json.dumps(export(provider, args.stream, start_ns=args.start_ns,
                            end_ns=args.end_ns, time_domain=TimeDomain.DEVICE_TIME,
                            authorized=True), indent=2))

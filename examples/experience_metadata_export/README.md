# Local recording stream coverage export

A narrow optional example using the Aria VRS data provider. It reads first/last
timestamps in DEVICE_TIME for explicitly selected streams; it does not read
sensor samples, infer activities, align devices or prove uninterrupted coverage.

Install Project Aria Tools following the upstream documentation. Identify
stream IDs and the device-clock interval from a recording you are authorized
to process. From this directory:

    python exporter.py /path/to/authorized.vrs --stream YOUR_STREAM_ID --start-ns 0 --end-ns 1000000000 --authorized
    python -m unittest test_exporter

Replace the placeholder stream and interval with actual local values. Output
contains stream identifiers, the selected interval and overlap boundaries.
It omits file paths, raw images, audio, biometrics, GNSS and sample values.
Even timestamps can be sensitive; inspect output before sharing it. No
automatic upload or cross-device time conversion is performed.

A downstream project such as [LifeCanvas OS](https://github.com/suhasagg/LifeCanvas-OS)
could consume an approved export via a future importer. No consumer smart
glasses integration or Gen1/Gen2 compatibility validation is claimed.

AI-assisted example. Scripted-provider tests and authorized real-recording
validation have not been executed.

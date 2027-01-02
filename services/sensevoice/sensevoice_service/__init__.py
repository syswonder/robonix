# Robonix SenseVoice ASR service (robonix.service.sensevoice)
#
# SenseVoice-small implementation of the speech ASR contracts
# (`robonix/service/speech/asr` + `asr_stream`) on CPU, via FunASR.
#
# Key modules:
#   service.py  — gRPC servicers and main entry point
#   backend.py  — SenseVoice ASR backend (one-shot + segment-based streaming)
#   audio.py    — audio format adaptation (any supported input → 16 kHz mono s16le)
#
# Entry point: python -m sensevoice_service.service

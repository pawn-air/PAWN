FROM ubuntu:24.04

ENV PATH=/opt/pawn-gcs-venv/bin:$PATH \
    PYTHONUNBUFFERED=1

RUN apt-get update \
    && apt-get install --yes --no-install-recommends \
        ca-certificates \
        libgl1 \
        libglib2.0-0t64 \
        python3-venv \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv /opt/pawn-gcs-venv

WORKDIR /opt/pawn-gcs

COPY requirements.txt ./
RUN python -m pip install --no-cache-dir -r requirements.txt

COPY config.toml ./
COPY pawn_gcs/ ./pawn_gcs/

CMD ["python", "-m", "pawn_gcs", "--sim", "--host", "0.0.0.0", "--no-browser"]

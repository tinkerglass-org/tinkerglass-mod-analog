FROM debian:bookworm-slim
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3 gcc libc6-dev ffmpeg clang lld && rm -rf /var/lib/apt/lists/*

WORKDIR /lab
COPY view/ view/
COPY hook/cp_mrc4.h hook/
COPY test/chain_test.c test/
COPY simulator/ simulator/
ENV PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
USER 1000:1000
HEALTHCHECK --interval=3s --timeout=3s --retries=10 \
    CMD ["python3", "-c", "import urllib.request; urllib.request.urlopen('http://127.0.0.1:8765/config', timeout=2).close()"]
CMD ["python3", "simulator/lab/web.py", "--container", "--results", "/results"]

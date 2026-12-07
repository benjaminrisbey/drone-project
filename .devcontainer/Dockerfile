# Development container: the same Ubuntu release and the same install script that CI uses.
# Build context is the repository root (see devcontainer.json).
FROM ubuntu:24.04

COPY scripts/install-tools-ubuntu.sh /tmp/install-tools-ubuntu.sh
RUN /tmp/install-tools-ubuntu.sh \
    && rm -rf /var/lib/apt/lists/* /tmp/install-tools-ubuntu.sh

# ubuntu:24.04 ships a non-root user called "ubuntu" (uid 1000).
USER ubuntu
WORKDIR /workspaces

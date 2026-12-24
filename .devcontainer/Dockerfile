# Development container: the same Ubuntu release and the same install script that CI uses.
# Build context is the repository root (see devcontainer.json). CI builds it when it or the
# script changes, and starts every tool in it (check-tools.sh).
#
# The image is named by its tag and not pinned to one build of it, on purpose: Ubuntu puts its
# security fixes out under this tag, and CI's jobs take GitHub's ubuntu-24.04 runner the same
# way. What has to be the same for everyone is the tools, and the script pins those.
FROM ubuntu:24.04

COPY scripts/install-tools-ubuntu.sh /tmp/install-tools-ubuntu.sh
RUN /tmp/install-tools-ubuntu.sh \
    && rm -rf /var/lib/apt/lists/* /tmp/install-tools-ubuntu.sh

# ubuntu:24.04 ships a non-root user called "ubuntu" (uid 1000).
USER ubuntu
WORKDIR /workspaces

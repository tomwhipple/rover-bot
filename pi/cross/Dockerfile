# The cross-build environment for the Pi's programs (rover-bot#56): Debian 13 (trixie), the Pi's own
# release, with Debian's arm64 cross compiler and the arm64 -dev packages the Pi's programs link.
# Everything that runs on the Pi is compiled here, on the lab server, and copied over.
#
# Reproducible and reviewed: the base image is pinned by digest, every package by exact version from
# a dated snapshot of Debian's archive (snapshot.sources), signatures on. The full install set,
# dependencies included, is install-plan.txt; the build stops, before it downloads a single .deb, if
# apt would install anything that file does not list (check-plan.sh). Nothing else is added: no curl
# to a shell, no pip, no other repository. Review record:
# ~/code/claude-runs/reviews/rover-bot-56-cross-build.*
#
# Network: the one RUN below that installs packages is the only step with any (apt, from
# snapshot.debian.org). It runs as root, as every package install does. The rest of the image build
# has none, and so does every `docker run` of it (pi/cross/cross.sh): as the unprivileged user
# `builder`, with a read-only root file system and no capabilities.
#
# Build it with `make cross-image`; nothing here has been built yet.

# debian:trixie (= debian:trixie-20261123), the linux/amd64 manifest of the index
# sha256:3cda3ca472ce45507a5109c6a3907093e24d9ae67d55954c9a07a45665dafba2.
FROM docker.io/library/debian@sha256:1c2fd3096624441883bc13fd646c376664b3ee8a990fde0f6246e567349512e9

COPY snapshot.sources /usr/share/rover-cross/snapshot.sources
COPY packages.txt install-plan.txt index-pins.txt check-plan.sh check-install.sh /usr/share/rover-cross/

RUN set -eu; \
    export DEBIAN_FRONTEND=noninteractive; \
    d=/usr/share/rover-cross; \
    sh "$d/check-install.sh" record /usr/share/rover-cross/base; \
    rm -f /etc/apt/sources.list /etc/apt/sources.list.d/debian.sources; \
    cp "$d/snapshot.sources" /etc/apt/sources.list.d/rover-snapshot.sources; \
    printf 'Acquire::Retries "5";\nAcquire::AllowInsecureRepositories "false";\nAPT::Install-Recommends "false";\nAPT::Install-Suggests "false";\n' > /etc/apt/apt.conf.d/90rover; \
    dpkg --add-architecture arm64; \
    apt-get update; \
    [ "$(ls /var/lib/apt/lists/*_InRelease | wc -l)" = 3 ]; \
    (cd /var/lib/apt/lists && sha256sum -c "$d/index-pins.txt"); \
    xargs -a "$d/packages.txt" apt-get -s install > /tmp/sim.txt; \
    sh "$d/check-plan.sh" sim /tmp/sim.txt "$d/install-plan.txt"; \
    xargs -a "$d/packages.txt" apt-get install -y; \
    rm -rf /var/lib/apt/lists/* /var/cache/apt/* /tmp/sim.txt

# No network from here on: what is installed is what the plan says, and the compilers answer.
RUN --network=none set -eu; \
    d=/usr/share/rover-cross; \
    dpkg-query -W -f '${Package}:${Architecture}=${Version}\n' | sort > "$d/installed.txt"; \
    sh "$d/check-plan.sh" installed "$d/install-plan.txt" < "$d/installed.txt"; \
    sh "$d/check-install.sh" compare "$d/base"; \
    sh "$d/check-install.sh" maint "$d/install-plan.txt" "$d/maintscripts.sha256"; \
    aarch64-linux-gnu-g++ --version | head -n 1 > "$d/compiler.txt"; \
    cmake --version | head -n 1 >> "$d/compiler.txt"; \
    useradd --create-home --uid 1000 --shell /usr/sbin/nologin builder

USER builder
WORKDIR /work

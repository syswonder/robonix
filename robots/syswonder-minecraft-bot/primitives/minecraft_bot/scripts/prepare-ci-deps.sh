#!/usr/bin/env bash
# Prime inputs that ForgeGradle otherwise resolves during project configuration.
set -euo pipefail
cache=${GRADLE_USER_HOME:?set GRADLE_USER_HOME}
fetch() {
  local dest=$1 digest=$2 url
  shift 2
  mkdir -p "$(dirname "$dest")"
  for url in "$@"; do
    if curl -fsSL --retry 3 --retry-all-errors --connect-timeout 15 --max-time 120 \
        "$url" -o "$dest.part" && printf '%s  %s\n' "$digest" "$dest.part" | sha256sum -c -; then
      mv "$dest.part" "$dest"
      return 0
    fi
  done
  rm -f "$dest.part"
  echo "Unable to verify $dest" >&2
  return 1
}

artifact=net/minecraftforge/renamer/2.0.4/renamer-2.0.4-all.jar
target="$cache/caches/forge_gradle/maven_downloader/$artifact"
fetch "$target" 86a5c5d35b87e19c3ea99ffdc6d8e12b2bca3067a646a40a9fd91b6dc0d9376c \
  "https://maven.minecraftforge.net/releases/$artifact" "https://maven.minecraftforge.net/$artifact"
# ForgeGradle uses this sidecar to recognize completed cache entries.
printf '%s' "$(md5sum "$target" | cut -d' ' -f1)" > "$target.md5"

artifact=org/spongepowered/mixin/0.8.5/mixin-0.8.5.jar
fetch "$cache/robonix-maven/$artifact" ca15a907e4d1f6b38cefed51d7df96a83347dcfb0bc8ced53111519e991d887d \
  "https://repo.spongepowered.org/repository/maven-public/$artifact" "https://maven.minecraftforge.net/$artifact"

# Mojang's 1.20.4 version manifest, downloads.client. ForgeGradle generates
# client-extra.jar locally from this original client, not from Maven Central.
fetch "$cache/caches/forge_gradle/minecraft_repo/versions/1.20.4/client.jar" \
  9221ab461a491bf9661cd8e773a5e662aaa43d600fa7970b8c12bbfb0431b838 \
  https://piston-data.mojang.com/v1/objects/fd19469fed4a4b4c15b2d5133985f0e3e7816a8a/client.jar

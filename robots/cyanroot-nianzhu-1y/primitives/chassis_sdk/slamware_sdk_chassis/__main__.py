"""Entry point used by scripts/start.sh: python -m slamware_sdk_chassis."""

from .provider import Runtime


def main():
    Runtime().run()


if __name__ == "__main__":
    main()

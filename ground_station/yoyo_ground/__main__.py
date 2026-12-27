import argparse
import logging


def main() -> int:
    parser = argparse.ArgumentParser(prog="yoyo_ground", description="Yoyo ground station backend")
    parser.add_argument("--port", type=int, default=8383, help="localhost port (default 8383)")
    parser.add_argument("--log-level", default="info", help="logging level (default info)")
    args = parser.parse_args()

    logging.basicConfig(
        level=getattr(logging, str(args.log_level).upper(), logging.INFO),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )

    import uvicorn

    from .api.server import create_app

    app = create_app()
    print(f"Ground station backend on http://127.0.0.1:{args.port} (Ctrl+C to stop)")
    uvicorn.run(app, host="127.0.0.1", port=args.port, log_level=str(args.log_level))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

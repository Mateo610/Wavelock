import argparse
import logging


def main() -> None:
    ap = argparse.ArgumentParser(description="Wavelock MCP server")
    ap.add_argument("--url", default="tcp:127.0.0.1:5760", help="MAVLink connection")
    ap.add_argument("--http", type=int, help="serve streamable HTTP on this port instead of stdio")
    args = ap.parse_args()
    logging.basicConfig(level=logging.WARNING)   # stdout belongs to the MCP stdio transport

    from ground.link import MavLink
    from ground.station import Station

    from .server import build_server

    link = MavLink(args.url)
    link.connect(timeout=60)
    link.wait_for(lambda s: s.rangefinder_m is not None, 60)
    link.ensure_origin(60)
    server = build_server(Station(link))
    if args.http:
        server.run(transport="streamable-http", port=args.http)
    else:
        server.run()


if __name__ == "__main__":
    main()

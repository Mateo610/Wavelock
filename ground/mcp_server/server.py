"""The drone as MCP tools. Every tool call becomes a Command(source="mcp") and goes through the arbiter.

    python -m ground.mcp_server --url tcp:127.0.0.1:5760              # stdio (Claude Desktop, etc.)
    python -m ground.mcp_server --url tcp:127.0.0.1:5760 --http 8765  # streamable HTTP

Design choices (the "LLM can't hurt anyone" story):
- Tools take plain metres/degrees; the arbiter enforces step, altitude, box, speed and rate limits and
  returns its reason, so the model can explain a refusal ("fly into the wall" -> refused: step 5 m > 1 m).
- An LLM can REQUEST takeoff but cannot confirm it: a human confirms (voice "confirm", two-thumbs-up
  gesture, or the UI). The tool tells the model this instead of failing silently.
- No tool exposes arming, disarming, raw MAVLink, parameters or failsafe settings.
"""

from __future__ import annotations

from mcp.server.mcpserver import MCPServer

from ground.arbiter import Command

INSTRUCTIONS = """You control Wavelock, a small indoor drone. Distances are metres in the drone's own frame
(forward/right/up), angles are degrees (positive = turn right). A safety system checks every call and may
refuse it; when that happens, tell the user the reason it gave. Keep moves small (<= 1 m). Takeoff needs a
human to confirm. Call `status` if you need to know whether the drone is flying."""


def build_server(station) -> MCPServer:
    mcp = MCPServer(name="wavelock", instructions=INSTRUCTIONS)

    def submit(**kw) -> dict:
        d = station.submit(Command(source="mcp", **kw))
        out = {"accepted": d.accepted, "reason": d.reason}
        if d.clamped:
            out["clamped"] = True
        return out

    @mcp.tool()
    def move(forward_m: float = 0.0, right_m: float = 0.0, up_m: float = 0.0) -> dict:
        """Move the drone relative to where it is facing. Negative values = back / left / down."""
        return submit(action="move", dx=forward_m, dy=right_m, dz=-up_m)

    @mcp.tool()
    def turn(degrees: float) -> dict:
        """Rotate in place. Positive = right (clockwise), negative = left."""
        return submit(action="yaw", yaw_deg=degrees)

    @mcp.tool()
    def hold() -> dict:
        """Stop and hover in place."""
        return submit(action="hold")

    @mcp.tool()
    def land() -> dict:
        """Land where the drone is."""
        return submit(action="land")

    @mcp.tool()
    def request_takeoff() -> dict:
        """Ask to take off. A human must confirm before the drone actually takes off."""
        out = submit(action="arm_takeoff", confirmed=False)
        if not out["accepted"] and out["reason"].startswith("confirm"):
            out["next_step"] = ("Ask the pilot to confirm takeoff: say 'take off' then 'confirm', hold "
                                "hold an open palm for 2 seconds, or press Confirm in the UI.")
        return out

    @mcp.tool()
    def follow(target: str = "pilot") -> dict:
        """Start following a person ("pilot" = the person flying)."""
        return submit(action="follow", target=target)

    @mcp.tool()
    def go_to_person(name: str) -> dict:
        """Find an enrolled person by name and fly to them (stays at a safe distance)."""
        return submit(action="goto_person", target=name)

    @mcp.tool()
    def orbit(target: str = "pilot", direction: str = "right") -> dict:
        """Circle around a person while facing them ("pilot" = the person flying). direction: "right" or
        "left" (which way the drone slides). The safety box may turn it into an arc that sweeps back."""
        return submit(action="orbit", target=target, dy=-1.0 if direction.lower().startswith("l") else 1.0)

    @mcp.tool()
    def stop_following() -> dict:
        """Stop following and hover."""
        return submit(action="stop_follow")

    @mcp.tool()
    def status() -> dict:
        """Current state: flying or not, mode, height above ground, position relative to takeoff."""
        s = station.link.snapshot()
        ox, oy = station.takeoff_xy or (s.x, s.y)
        return {"armed": s.armed, "mode": s.mode, "height_m": round(s.alt, 2),
                "north_m": round(s.x - ox, 2), "east_m": round(s.y - oy, 2), "heading_deg": round(s.yaw_deg),
                "position_tracking_ok": s.flow_ok_since is not None}

    return mcp

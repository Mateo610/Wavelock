"""Drone video ingest: RTP over UDP 5600, H.264 (Gazebo GstCameraPlugin) or H.265 (OpenIPC / Wyvern Link)."""

from ground.video.source import VideoSource, sdp_for

__all__ = ["VideoSource", "sdp_for"]

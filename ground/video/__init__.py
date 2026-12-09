"""Drone video ingest: RTP over UDP 5600. H.264 from Gazebo (GstCameraPlugin), H.265 from the WiFiLink 2."""

from ground.video.source import VideoSource, rtp_payload_type, sdp_for, sniff_payload_type

__all__ = ["VideoSource", "rtp_payload_type", "sdp_for", "sniff_payload_type"]

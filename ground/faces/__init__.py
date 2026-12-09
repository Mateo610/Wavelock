"""Face gallery: enrol people from photos (with their consent), recognise them in the drone camera."""

from ground.faces.gallery import DEFAULT_DIR, Gallery, Match, normalise_name
from ground.faces.matcher import FaceMatcher

__all__ = ["DEFAULT_DIR", "FaceMatcher", "Gallery", "Match", "normalise_name"]

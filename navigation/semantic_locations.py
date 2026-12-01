"""Configured destinations and replaceable availability lookup."""
import json
import unicodedata


def normalize(value):
    value = unicodedata.normalize("NFD", value.casefold().replace("đ", "d"))
    return " ".join("".join(c for c in value if not unicodedata.combining(c)).replace("_", " ").split())


class Locations:
    def __init__(self, path, nodes):
        self.names = {}
        self.availability = lambda row: row["available"]
        for row in json.loads(path.read_text(encoding="utf8")):
            if nodes.get(row["target_node"]) != row["position"] or row["target_node"] not in nodes:
                raise ValueError("Invalid semantic waypoint: " + row["location_id"])
            if type(row["available"]) is not bool:
                raise ValueError("Invalid availability")
            for name in {normalize(n) for n in [row["location_id"], row["display_name"], *row["aliases"]]}:
                if not name or name in self.names:
                    raise ValueError("Duplicate or empty location name: " + name)
                self.names[name] = row

    def resolve(self, name: str) -> dict:
        """Return the configured destination for an ID or localized name."""
        try:
            return self.names[normalize(name)]
        except KeyError as exc:
            raise ValueError("Unknown location: " + name) from exc

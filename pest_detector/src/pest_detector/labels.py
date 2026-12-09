"""The kinds of pest sign, shared by the detector, the sign mapper and the report."""

# The detector's classes. On /pest_detection/detections a sign's class id is its index
# here plus 1: 1 termite_mud_tube, 2 rodent_droppings, 3 rodent_burrow.
LABELS = ("termite_mud_tube", "rodent_droppings", "rodent_burrow")

# What the report and the map labels call them
NAMES = {"termite_mud_tube": "Termite mud tube", "rodent_droppings": "Rodent droppings", "rodent_burrow": "Rodent burrow"}

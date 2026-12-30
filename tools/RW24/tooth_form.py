"""Design geometry in head coordinates. y=0 is the working face. All lengths in mm."""
from math import cos,sin,radians
# Straight flanks with a shallow crest chamfer. Repeat counterclockwise.
tooth=[(0,17.60),(0,20.25),(.7,20.5),(1.8,20.5),(11.,17.6)]
outline=[(r*cos(radians(15*j+a)),r*sin(radians(15*j+a))) for j in range(24) for a,r in tooth]
nose=[(17.8,0),(17.8,-.60),(21.6,-3.10),(26,-3.10),(26,-4),(32,-4),(32,4),(26,4),(26,3.1),(21.6,3.1),(21.6,0)]

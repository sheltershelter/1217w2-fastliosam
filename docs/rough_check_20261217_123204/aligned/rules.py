"""Frame-cell voting for offline terrain maps. Lengths in metres."""
import numpy as np

def votes(index, mask, excluded, count, second, lowest, floor, top, rows):
    def total(which):
        return np.bincount(index[which], minlength=rows)
    # A frame that cannot supply a second return cannot disprove an obstacle.
    eligible = mask & ~excluded & (count >= 2)
    high = second >= floor[index] + .16
    not_overhead = (second <= floor[index] + .8) | (lowest > floor[index] + .16)
    positive = total(eligible & high & not_overhead)
    low = lowest < top[index] - .18
    # Never discard a low return just because that frame also contains a follower.
    negative = total(mask & low)
    negative_obs = total(mask & (~excluded | low))
    def persistent(hits, obs):
        return hits >= np.maximum(3, (obs+3)//4)
    return persistent(positive,total(eligible)), persistent(negative,negative_obs)

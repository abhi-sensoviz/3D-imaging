"""Stripe patterns for the XX3D-013 projector.

A card is (axis, values). "vertical" stripes need 1280 values, one per column.
"horizontal" stripes need 720 values, one per row. Every value is 0 to 255.
The order of the cards in each set is the order the images must be captured in.
"""
import math

WIDTH, HEIGHT = 1280, 720
LOW, HIGH = 25, 229                      # brightness range of the vendor's own fringe cards

# (fringes across the picture, phase steps), coarse to fine.
SCAN_COLUMNS = ((1, 4), (8, 4), (64, 8))       # same as the control panel's default fringe set
SCAN_ROWS = ((1, 4), (8, 4), (64, 8))          # the same over the 720 rows, for horizontal stripes
CALIBRATION_COLUMNS = ((1, 3), (8, 3), (64, 4))
CALIBRATION_ROWS = ((1, 3), (6, 3), (36, 4))


def flat(level):
    return "vertical", bytes([level]) * WIDTH


def stripes(axis, count, shift=0.0, low=0, high=255, sharp=False):
    """`count` even stripes, moved by `shift` of their distance (0 to 1): smooth waves, or with sharp edges."""
    n = WIDTH if axis == "vertical" else HEIGHT
    mid, amp = (high + low) / 2, (high - low) / 2
    waves = [math.cos(2 * math.pi * (count * i / n + shift)) for i in range(n)]
    if sharp:
        return axis, bytes(high if w > 0 else low for w in waves)
    return axis, bytes(round(mid + amp * w) for w in waves)


def lines(axis, centres, width=10, low=0, high=255):
    """Lines that are `width` pixels wide. centres: 0 is the left or top edge of the picture, 1 the right or bottom edge."""
    n = WIDTH if axis == "vertical" else HEIGHT
    starts = [round(centre * n - width / 2) for centre in centres]
    return axis, bytes(high if any(s <= i < s + width for s in starts) else low for i in range(n))


def line(axis, centre=0.5, width=10, low=0, high=255):
    return lines(axis, [centre], width, low, high)


def _fringes(axis, sets):
    return [stripes(axis, count, k / steps, LOW, HIGH) for count, steps in sets for k in range(steps)]


def scan_cards():
    """18 cards: white, black, then vertical fringes 1 x 4, 8 x 4 and 64 x 8 steps."""
    return [flat(255), flat(0)] + _fringes("vertical", SCAN_COLUMNS)


def scan_rows_cards():
    """18 cards like the scan set, with horizontal fringes: for a light that sits beside the camera along its own
    short side, as on a bar with one camera between two lights."""
    return [flat(255), flat(0)] + _fringes("horizontal", SCAN_ROWS)


def calibration_cards():
    """21 cards, the most one play command accepts: white, 10 vertical and 10 horizontal fringe cards."""
    return [flat(255)] + _fringes("vertical", CALIBRATION_COLUMNS) + _fringes("horizontal", CALIBRATION_ROWS)


def ramp_cards():
    """21 flat greys from 0 to 255, to check that brightness is proportional to the value."""
    return [flat(round(255 * k / 20)) for k in range(21)]


def line_cards():
    """21 cards with three lines each, 11 vertical and 10 horizontal, from wide to narrow: the first set of the
    control panel."""
    places = 0.25, 0.5, 0.75
    return ([lines("vertical", places, width) for width in range(220, 0, -20)]
            + [lines("horizontal", places, width) for width in range(123, 3, -12)])


def factory_cards():
    """The 23 cards the projector ships with in slots 0x00 to 0x16, worked out from the vendor's
    pictures: 40, 34, 29 and 128 fringes in 4 steps each, then a 7-bit Gray code."""
    cards = _fringes("vertical", ((40, 4), (34, 4), (29, 4), (128, 4)))
    for bit in range(6, -1, -1):
        level = [((z ^ (z >> 1)) >> bit & 1) ^ (bit == 6) for z in (x // 10 for x in range(WIDTH))]
        cards.append(("vertical", bytes(255 * v for v in level)))
    return cards


def grid_cards(columns, rows, sharp=True):
    """20 cards, vertical and horizontal stripes in turn. Played at 120 cards per second, the eye sees a grid."""
    return [stripes("vertical", columns, sharp=sharp), stripes("horizontal", rows, sharp=sharp)] * 10


def fixed_picture(number):
    """A built-in card as a 720 x 1280 picture. Redrawn from the manuals, so the real one may differ a little."""
    import cv2
    import numpy as np
    picture = np.zeros((HEIGHT, WIDTH), np.uint8)
    x, y = WIDTH // 2, HEIGHT // 2
    if number == 0x30:
        picture[:] = 255
    elif number == 0x1C:
        rows, columns = np.indices(picture.shape) // 80
        picture[(rows + columns) % 2 == 0] = 255
    elif number == 0x19:
        place = np.random.default_rng(4)
        for u, v in zip(place.integers(0, WIDTH, 6000), place.integers(0, HEIGHT, 6000)):
            cv2.circle(picture, (int(u), int(v)), 4, 255, -1)
    elif number == 0x17:
        picture[y - 60:y + 60, x - 2:x + 2] = picture[y - 2:y + 2, x - 60:x + 60] = 255
    elif number in (0x18, 0x1A):
        for part in (0.5,) if number == 0x18 else (0.25, 0.5, 0.75):
            picture[:, int(part * WIDTH) - 2:int(part * WIDTH) + 2] = 255
            picture[int(part * HEIGHT) - 2:int(part * HEIGHT) + 2] = 255
    return picture


SETS = {"scan": scan_cards, "scan-rows": scan_rows_cards, "calibration": calibration_cards, "ramp": ramp_cards,
        "lines": line_cards, "factory": factory_cards}

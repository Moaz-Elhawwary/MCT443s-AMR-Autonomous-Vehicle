try:
    import lgpio
except ImportError:
    lgpio = None

from amr_control import settings as S

_handle = None


def available() -> bool:
    return lgpio is not None


def chip():
    global _handle
    if lgpio is None:
        raise RuntimeError("lgpio not installed (apt install python3-lgpio)")
    if _handle is None:
        _handle = lgpio.gpiochip_open(S.GPIO_CHIP)
    return _handle


def pins_set(*pins) -> bool:
    return all(p is not None for p in pins) and available()

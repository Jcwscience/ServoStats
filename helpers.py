def remap(value, from_min=0, from_max=100, to_min=10, to_max=170, round_to_int=True):
    # Remap a value from one range to another
    from_span = from_max - from_min
    to_span = to_max - to_min
    scaled_value = (value - from_min) / from_span
    result = to_min + (scaled_value * to_span)
    if round_to_int:
        result = int(round(result))
    return result
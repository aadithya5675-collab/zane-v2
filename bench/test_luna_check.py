"""python bench/test_luna_check.py: what the TF-Luna's test says, without one"""
from luna_check import words

assert words([]).startswith('No distances')
assert words([(45, 900)] * 50) == '50 readings, 45 cm, strength 900: +0 cm against flat ground'
assert words([(69, 900)] * 50).endswith(': -10 cm against flat ground') and words([(33, 900)] * 50).endswith(': +5 cm against flat ground')
assert words([(0, 30)] * 40 + [(45, 300)] * 10) == '50 readings, 40 without a good echo, strength 30'
print('luna check ok')

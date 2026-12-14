from types import SimpleNamespace

from treasure_hunter.knowledge import facts_from_clue, locations_in


def answer(**fields):
    base = dict(clue_locations=[], key_location='', treasure_location='',
                key_here=False, treasure_here=False)
    base.update(fields)
    return SimpleNamespace(**base)


def test_marker_1_points_to_c():
    assert facts_from_clue(answer(clue_locations=['C']), 'a') == ['(target c)']


def test_marker_3_reveals_key_and_treasure():
    facts = facts_from_clue(answer(key_location='B', treasure_location='D'), 'c')
    assert facts == ['(key_at b)', '(target b)', '(treasure_at d)', '(target d)']


def test_several_clue_locations_and_no_duplicates():
    facts = facts_from_clue(answer(clue_locations=['B', 'C', 'B'], key_location='C'), 'a')
    assert facts == ['(target b)', '(target c)', '(key_at c)']


def test_key_and_treasure_here():
    facts = facts_from_clue(answer(key_here=True, treasure_here=True), 'd')
    assert facts == ['(key_at d)', '(treasure_at d)']


def test_locations_in():
    assert locations_in('(key_at b)') == ['b']

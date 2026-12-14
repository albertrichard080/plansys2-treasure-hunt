"""Translation of an oracle answer into PDDL facts."""


def facts_from_clue(answer, here):
    """
    Facts to add to the problem after reading the clue at location 'here'.

    Besides the three fields of the slides (clue_locations, key_location,
    treasure_location) key_here and treasure_here are used too, so a hunt where a
    marker only says "the key is here" can still be solved.
    """
    facts = []

    def add(fact):
        if fact not in facts:
            facts.append(fact)

    for location in answer.clue_locations:
        if location.strip():
            add(f'(target {location.strip().lower()})')
    if answer.key_location.strip():
        key = answer.key_location.strip().lower()
        add(f'(key_at {key})')
        add(f'(target {key})')
    if answer.treasure_location.strip():
        treasure = answer.treasure_location.strip().lower()
        add(f'(treasure_at {treasure})')
        add(f'(target {treasure})')
    if answer.key_here:
        add(f'(key_at {here})')
    if answer.treasure_here:
        add(f'(treasure_at {here})')
    return facts


def locations_in(fact):
    """Arguments of a fact such as '(key_at b)'."""
    return fact.strip('()').split()[1:]

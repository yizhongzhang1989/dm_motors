"""Compare broker registrations by identity, independent of registration order."""


def clients_match(row, expected):
    names = list(row['client_names'])
    tokens = list(row['client_tokens'])
    if (len(names) != len(expected) or len(tokens) != len(expected)
            or len(set(names)) != len(names) or len(set(tokens)) != len(tokens)):
        return False
    return dict(zip(names, tokens)) == {item['name']: item['token'] for item in expected}

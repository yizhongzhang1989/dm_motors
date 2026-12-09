"""Encode an explicitly pinned generated ROS schema without per-field type discovery.

The result preserves all fields, their order and values. This supports the
primitive, nested-message and primitive-array fields of the completion witness;
it is not a general replacement for rosidl_runtime_py.convert.
"""
import array
import hashlib
import json
import operator


PRIMITIVES = {'boolean', 'bool', 'byte', 'char', 'octet', 'float', 'double',
              'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64',
              'uint64', 'string', 'wstring'}


def describe(message_type):
    """Return the complete supported schema before encoding any live message."""
    seen = set()

    def visit(cls):
        if cls in seen:
            raise ValueError('Recursive schemas are unsupported')
        seen.add(cls)
        sample = cls()
        fields = cls.get_fields_and_field_types()
        if tuple(cls.__slots__) != tuple('_' + name for name in fields):
            raise ValueError('Generated field/slot order differs')
        children, arrays = {}, {}
        for name, kind in fields.items():
            value = getattr(sample, '_' + name)
            if kind in PRIMITIVES:
                continue
            if hasattr(type(value), 'get_fields_and_field_types'):
                children[name] = visit(type(value))
            elif type(value) is array.array:
                arrays[name] = dict(storage='array', typecode=value.typecode)
            else:
                raise ValueError('Unsupported generated field: ' + name + ': ' + kind)
        seen.remove(cls)
        return dict(type=cls.__module__ + '.' + cls.__qualname__,
                    fields=list(fields.items()), children=children, arrays=arrays)

    return visit(message_type)


def fingerprint(schema):
    return hashlib.sha256(json.dumps(schema, separators=(',', ':'),
                                     sort_keys=True).encode()).hexdigest()


class FrozenMessageEncoder:
    def __init__(self, message_type, expected_schema_sha256):
        self.schema = describe(message_type)
        self.schema_sha256 = fingerprint(self.schema)
        if self.schema_sha256 != expected_schema_sha256:
            raise ValueError('Generated message schema differs from the reviewed pin')

        def build(cls, schema):
            names = tuple(name for name, _ in schema['fields'])
            getter = operator.attrgetter(*('_' + name for name in names))
            sample = cls()
            nested = tuple((names.index(name), name,
                            build(type(getattr(sample, '_' + name)), child))
                           for name, child in schema['children'].items())
            arrays = tuple((names.index(name), name, metadata['typecode'])
                           for name, metadata in schema['arrays'].items())

            def encode(message):
                if type(message) is not cls:
                    raise TypeError('Generated message type differs')
                values = getter(message)
                if len(names) == 1:
                    values = (values,)
                result = dict(zip(names, values))
                for index, name, converter in nested:
                    result[name] = converter(values[index])
                for index, name, code in arrays:
                    value = values[index]
                    if type(value) is not array.array or value.typecode != code:
                        raise TypeError('Generated primitive array storage differs')
                    result[name] = value.tolist()
                return result

            return encode

        self._encode = build(message_type, self.schema)

    def __call__(self, message):
        return self._encode(message)

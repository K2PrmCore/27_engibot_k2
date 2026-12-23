# generated from rosidl_generator_py/resource/_idl.py.em
# with input from engibot_interfaces:msg/KeyboardInput.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_KeyboardInput(type):
    """Metaclass of message 'KeyboardInput'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('engibot_interfaces')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'engibot_interfaces.msg.KeyboardInput')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__keyboard_input
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__keyboard_input
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__keyboard_input
            cls._TYPE_SUPPORT = module.type_support_msg__msg__keyboard_input
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__keyboard_input

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class KeyboardInput(metaclass=Metaclass_KeyboardInput):
    """Message class 'KeyboardInput'."""

    __slots__ = [
        '_header',
        '_is_online',
        '_enabled',
        '_sa',
        '_sc',
        '_rocker_r',
        '_rocker_r1',
        '_rocker_l',
        '_rocker_l1',
        '_operation_seq',
        '_disable_seq',
        '_enable_seq',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'is_online': 'boolean',
        'enabled': 'boolean',
        'sa': 'uint8',
        'sc': 'uint8',
        'rocker_r': 'int16',
        'rocker_r1': 'int16',
        'rocker_l': 'int16',
        'rocker_l1': 'int16',
        'operation_seq': 'uint64',
        'disable_seq': 'uint64',
        'enable_seq': 'uint64',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.is_online = kwargs.get('is_online', bool())
        self.enabled = kwargs.get('enabled', bool())
        self.sa = kwargs.get('sa', int())
        self.sc = kwargs.get('sc', int())
        self.rocker_r = kwargs.get('rocker_r', int())
        self.rocker_r1 = kwargs.get('rocker_r1', int())
        self.rocker_l = kwargs.get('rocker_l', int())
        self.rocker_l1 = kwargs.get('rocker_l1', int())
        self.operation_seq = kwargs.get('operation_seq', int())
        self.disable_seq = kwargs.get('disable_seq', int())
        self.enable_seq = kwargs.get('enable_seq', int())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.is_online != other.is_online:
            return False
        if self.enabled != other.enabled:
            return False
        if self.sa != other.sa:
            return False
        if self.sc != other.sc:
            return False
        if self.rocker_r != other.rocker_r:
            return False
        if self.rocker_r1 != other.rocker_r1:
            return False
        if self.rocker_l != other.rocker_l:
            return False
        if self.rocker_l1 != other.rocker_l1:
            return False
        if self.operation_seq != other.operation_seq:
            return False
        if self.disable_seq != other.disable_seq:
            return False
        if self.enable_seq != other.enable_seq:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if __debug__:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @builtins.property
    def is_online(self):
        """Message field 'is_online'."""
        return self._is_online

    @is_online.setter
    def is_online(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'is_online' field must be of type 'bool'"
        self._is_online = value

    @builtins.property
    def enabled(self):
        """Message field 'enabled'."""
        return self._enabled

    @enabled.setter
    def enabled(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'enabled' field must be of type 'bool'"
        self._enabled = value

    @builtins.property
    def sa(self):
        """Message field 'sa'."""
        return self._sa

    @sa.setter
    def sa(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'sa' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'sa' field must be an unsigned integer in [0, 255]"
        self._sa = value

    @builtins.property
    def sc(self):
        """Message field 'sc'."""
        return self._sc

    @sc.setter
    def sc(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'sc' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'sc' field must be an unsigned integer in [0, 255]"
        self._sc = value

    @builtins.property
    def rocker_r(self):
        """Message field 'rocker_r'."""
        return self._rocker_r

    @rocker_r.setter
    def rocker_r(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'rocker_r' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'rocker_r' field must be an integer in [-32768, 32767]"
        self._rocker_r = value

    @builtins.property
    def rocker_r1(self):
        """Message field 'rocker_r1'."""
        return self._rocker_r1

    @rocker_r1.setter
    def rocker_r1(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'rocker_r1' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'rocker_r1' field must be an integer in [-32768, 32767]"
        self._rocker_r1 = value

    @builtins.property
    def rocker_l(self):
        """Message field 'rocker_l'."""
        return self._rocker_l

    @rocker_l.setter
    def rocker_l(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'rocker_l' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'rocker_l' field must be an integer in [-32768, 32767]"
        self._rocker_l = value

    @builtins.property
    def rocker_l1(self):
        """Message field 'rocker_l1'."""
        return self._rocker_l1

    @rocker_l1.setter
    def rocker_l1(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'rocker_l1' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'rocker_l1' field must be an integer in [-32768, 32767]"
        self._rocker_l1 = value

    @builtins.property
    def operation_seq(self):
        """Message field 'operation_seq'."""
        return self._operation_seq

    @operation_seq.setter
    def operation_seq(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'operation_seq' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'operation_seq' field must be an unsigned integer in [0, 18446744073709551615]"
        self._operation_seq = value

    @builtins.property
    def disable_seq(self):
        """Message field 'disable_seq'."""
        return self._disable_seq

    @disable_seq.setter
    def disable_seq(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'disable_seq' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'disable_seq' field must be an unsigned integer in [0, 18446744073709551615]"
        self._disable_seq = value

    @builtins.property
    def enable_seq(self):
        """Message field 'enable_seq'."""
        return self._enable_seq

    @enable_seq.setter
    def enable_seq(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'enable_seq' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'enable_seq' field must be an unsigned integer in [0, 18446744073709551615]"
        self._enable_seq = value

# generated from rosidl_generator_py/resource/_idl.py.em
# with input from engibot_interfaces:msg/InputState.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_InputState(type):
    """Metaclass of message 'InputState'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'SWITCH_LOW': 1,
        'SWITCH_HIGH': 2,
        'SWITCH_CENTER': 3,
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
                'engibot_interfaces.msg.InputState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__input_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__input_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__input_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__input_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__input_state

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'SWITCH_LOW': cls.__constants['SWITCH_LOW'],
            'SWITCH_HIGH': cls.__constants['SWITCH_HIGH'],
            'SWITCH_CENTER': cls.__constants['SWITCH_CENTER'],
        }

    @property
    def SWITCH_LOW(self):
        """Message constant 'SWITCH_LOW'."""
        return Metaclass_InputState.__constants['SWITCH_LOW']

    @property
    def SWITCH_HIGH(self):
        """Message constant 'SWITCH_HIGH'."""
        return Metaclass_InputState.__constants['SWITCH_HIGH']

    @property
    def SWITCH_CENTER(self):
        """Message constant 'SWITCH_CENTER'."""
        return Metaclass_InputState.__constants['SWITCH_CENTER']


class InputState(metaclass=Metaclass_InputState):
    """
    Message class 'InputState'.

    Constants:
      SWITCH_LOW
      SWITCH_HIGH
      SWITCH_CENTER
    """

    __slots__ = [
        '_header',
        '_source',
        '_is_online',
        '_stream_session',
        '_packet_sequence',
        '_disconnect_seq',
        '_buttons',
        '_left_trigger',
        '_right_trigger',
        '_left_stick_x',
        '_left_stick_y',
        '_right_stick_x',
        '_right_stick_y',
        '_sa',
        '_sb',
        '_sc',
        '_sd',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'source': 'string',
        'is_online': 'boolean',
        'stream_session': 'uint64',
        'packet_sequence': 'uint64',
        'disconnect_seq': 'uint64',
        'buttons': 'uint16',
        'left_trigger': 'uint8',
        'right_trigger': 'uint8',
        'left_stick_x': 'int16',
        'left_stick_y': 'int16',
        'right_stick_x': 'int16',
        'right_stick_y': 'int16',
        'sa': 'uint8',
        'sb': 'uint8',
        'sc': 'uint8',
        'sd': 'uint8',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint16'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('int16'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.source = kwargs.get('source', str())
        self.is_online = kwargs.get('is_online', bool())
        self.stream_session = kwargs.get('stream_session', int())
        self.packet_sequence = kwargs.get('packet_sequence', int())
        self.disconnect_seq = kwargs.get('disconnect_seq', int())
        self.buttons = kwargs.get('buttons', int())
        self.left_trigger = kwargs.get('left_trigger', int())
        self.right_trigger = kwargs.get('right_trigger', int())
        self.left_stick_x = kwargs.get('left_stick_x', int())
        self.left_stick_y = kwargs.get('left_stick_y', int())
        self.right_stick_x = kwargs.get('right_stick_x', int())
        self.right_stick_y = kwargs.get('right_stick_y', int())
        self.sa = kwargs.get('sa', int())
        self.sb = kwargs.get('sb', int())
        self.sc = kwargs.get('sc', int())
        self.sd = kwargs.get('sd', int())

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
        if self.source != other.source:
            return False
        if self.is_online != other.is_online:
            return False
        if self.stream_session != other.stream_session:
            return False
        if self.packet_sequence != other.packet_sequence:
            return False
        if self.disconnect_seq != other.disconnect_seq:
            return False
        if self.buttons != other.buttons:
            return False
        if self.left_trigger != other.left_trigger:
            return False
        if self.right_trigger != other.right_trigger:
            return False
        if self.left_stick_x != other.left_stick_x:
            return False
        if self.left_stick_y != other.left_stick_y:
            return False
        if self.right_stick_x != other.right_stick_x:
            return False
        if self.right_stick_y != other.right_stick_y:
            return False
        if self.sa != other.sa:
            return False
        if self.sb != other.sb:
            return False
        if self.sc != other.sc:
            return False
        if self.sd != other.sd:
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
    def source(self):
        """Message field 'source'."""
        return self._source

    @source.setter
    def source(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'source' field must be of type 'str'"
        self._source = value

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
    def stream_session(self):
        """Message field 'stream_session'."""
        return self._stream_session

    @stream_session.setter
    def stream_session(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'stream_session' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'stream_session' field must be an unsigned integer in [0, 18446744073709551615]"
        self._stream_session = value

    @builtins.property
    def packet_sequence(self):
        """Message field 'packet_sequence'."""
        return self._packet_sequence

    @packet_sequence.setter
    def packet_sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'packet_sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'packet_sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._packet_sequence = value

    @builtins.property
    def disconnect_seq(self):
        """Message field 'disconnect_seq'."""
        return self._disconnect_seq

    @disconnect_seq.setter
    def disconnect_seq(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'disconnect_seq' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'disconnect_seq' field must be an unsigned integer in [0, 18446744073709551615]"
        self._disconnect_seq = value

    @builtins.property
    def buttons(self):
        """Message field 'buttons'."""
        return self._buttons

    @buttons.setter
    def buttons(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'buttons' field must be of type 'int'"
            assert value >= 0 and value < 65536, \
                "The 'buttons' field must be an unsigned integer in [0, 65535]"
        self._buttons = value

    @builtins.property
    def left_trigger(self):
        """Message field 'left_trigger'."""
        return self._left_trigger

    @left_trigger.setter
    def left_trigger(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'left_trigger' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'left_trigger' field must be an unsigned integer in [0, 255]"
        self._left_trigger = value

    @builtins.property
    def right_trigger(self):
        """Message field 'right_trigger'."""
        return self._right_trigger

    @right_trigger.setter
    def right_trigger(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'right_trigger' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'right_trigger' field must be an unsigned integer in [0, 255]"
        self._right_trigger = value

    @builtins.property
    def left_stick_x(self):
        """Message field 'left_stick_x'."""
        return self._left_stick_x

    @left_stick_x.setter
    def left_stick_x(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'left_stick_x' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'left_stick_x' field must be an integer in [-32768, 32767]"
        self._left_stick_x = value

    @builtins.property
    def left_stick_y(self):
        """Message field 'left_stick_y'."""
        return self._left_stick_y

    @left_stick_y.setter
    def left_stick_y(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'left_stick_y' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'left_stick_y' field must be an integer in [-32768, 32767]"
        self._left_stick_y = value

    @builtins.property
    def right_stick_x(self):
        """Message field 'right_stick_x'."""
        return self._right_stick_x

    @right_stick_x.setter
    def right_stick_x(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'right_stick_x' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'right_stick_x' field must be an integer in [-32768, 32767]"
        self._right_stick_x = value

    @builtins.property
    def right_stick_y(self):
        """Message field 'right_stick_y'."""
        return self._right_stick_y

    @right_stick_y.setter
    def right_stick_y(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'right_stick_y' field must be of type 'int'"
            assert value >= -32768 and value < 32768, \
                "The 'right_stick_y' field must be an integer in [-32768, 32767]"
        self._right_stick_y = value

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
    def sb(self):
        """Message field 'sb'."""
        return self._sb

    @sb.setter
    def sb(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'sb' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'sb' field must be an unsigned integer in [0, 255]"
        self._sb = value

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
    def sd(self):
        """Message field 'sd'."""
        return self._sd

    @sd.setter
    def sd(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'sd' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'sd' field must be an unsigned integer in [0, 255]"
        self._sd = value

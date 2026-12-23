# generated from rosidl_generator_py/resource/_idl.py.em
# with input from input_interface:msg/GamepadInput.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_GamepadInput(type):
    """Metaclass of message 'GamepadInput'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'DPAD_UP': 1,
        'DPAD_DOWN': 2,
        'DPAD_LEFT': 4,
        'DPAD_RIGHT': 8,
        'START': 16,
        'BACK': 32,
        'LEFT_THUMB': 64,
        'RIGHT_THUMB': 128,
        'LEFT_SHOULDER': 256,
        'RIGHT_SHOULDER': 512,
        'A': 4096,
        'B': 8192,
        'X': 16384,
        'Y': 32768,
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('input_interface')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'input_interface.msg.GamepadInput')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__gamepad_input
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__gamepad_input
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__gamepad_input
            cls._TYPE_SUPPORT = module.type_support_msg__msg__gamepad_input
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__gamepad_input

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'DPAD_UP': cls.__constants['DPAD_UP'],
            'DPAD_DOWN': cls.__constants['DPAD_DOWN'],
            'DPAD_LEFT': cls.__constants['DPAD_LEFT'],
            'DPAD_RIGHT': cls.__constants['DPAD_RIGHT'],
            'START': cls.__constants['START'],
            'BACK': cls.__constants['BACK'],
            'LEFT_THUMB': cls.__constants['LEFT_THUMB'],
            'RIGHT_THUMB': cls.__constants['RIGHT_THUMB'],
            'LEFT_SHOULDER': cls.__constants['LEFT_SHOULDER'],
            'RIGHT_SHOULDER': cls.__constants['RIGHT_SHOULDER'],
            'A': cls.__constants['A'],
            'B': cls.__constants['B'],
            'X': cls.__constants['X'],
            'Y': cls.__constants['Y'],
        }

    @property
    def DPAD_UP(self):
        """Message constant 'DPAD_UP'."""
        return Metaclass_GamepadInput.__constants['DPAD_UP']

    @property
    def DPAD_DOWN(self):
        """Message constant 'DPAD_DOWN'."""
        return Metaclass_GamepadInput.__constants['DPAD_DOWN']

    @property
    def DPAD_LEFT(self):
        """Message constant 'DPAD_LEFT'."""
        return Metaclass_GamepadInput.__constants['DPAD_LEFT']

    @property
    def DPAD_RIGHT(self):
        """Message constant 'DPAD_RIGHT'."""
        return Metaclass_GamepadInput.__constants['DPAD_RIGHT']

    @property
    def START(self):
        """Message constant 'START'."""
        return Metaclass_GamepadInput.__constants['START']

    @property
    def BACK(self):
        """Message constant 'BACK'."""
        return Metaclass_GamepadInput.__constants['BACK']

    @property
    def LEFT_THUMB(self):
        """Message constant 'LEFT_THUMB'."""
        return Metaclass_GamepadInput.__constants['LEFT_THUMB']

    @property
    def RIGHT_THUMB(self):
        """Message constant 'RIGHT_THUMB'."""
        return Metaclass_GamepadInput.__constants['RIGHT_THUMB']

    @property
    def LEFT_SHOULDER(self):
        """Message constant 'LEFT_SHOULDER'."""
        return Metaclass_GamepadInput.__constants['LEFT_SHOULDER']

    @property
    def RIGHT_SHOULDER(self):
        """Message constant 'RIGHT_SHOULDER'."""
        return Metaclass_GamepadInput.__constants['RIGHT_SHOULDER']

    @property
    def A(self):
        """Message constant 'A'."""
        return Metaclass_GamepadInput.__constants['A']

    @property
    def B(self):
        """Message constant 'B'."""
        return Metaclass_GamepadInput.__constants['B']

    @property
    def X(self):
        """Message constant 'X'."""
        return Metaclass_GamepadInput.__constants['X']

    @property
    def Y(self):
        """Message constant 'Y'."""
        return Metaclass_GamepadInput.__constants['Y']


class GamepadInput(metaclass=Metaclass_GamepadInput):
    """
    Message class 'GamepadInput'.

    Constants:
      DPAD_UP
      DPAD_DOWN
      DPAD_LEFT
      DPAD_RIGHT
      START
      BACK
      LEFT_THUMB
      RIGHT_THUMB
      LEFT_SHOULDER
      RIGHT_SHOULDER
      A
      B
      X
      Y
    """

    __slots__ = [
        '_header',
        '_is_online',
        '_receiver_session',
        '_session',
        '_sequence',
        '_disable_seq',
        '_buttons',
        '_left_trigger',
        '_right_trigger',
        '_left_stick_x',
        '_left_stick_y',
        '_right_stick_x',
        '_right_stick_y',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'is_online': 'boolean',
        'receiver_session': 'uint64',
        'session': 'uint64',
        'sequence': 'uint64',
        'disable_seq': 'uint64',
        'buttons': 'uint16',
        'left_trigger': 'uint8',
        'right_trigger': 'uint8',
        'left_stick_x': 'int16',
        'left_stick_y': 'int16',
        'right_stick_x': 'int16',
        'right_stick_y': 'int16',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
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
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.is_online = kwargs.get('is_online', bool())
        self.receiver_session = kwargs.get('receiver_session', int())
        self.session = kwargs.get('session', int())
        self.sequence = kwargs.get('sequence', int())
        self.disable_seq = kwargs.get('disable_seq', int())
        self.buttons = kwargs.get('buttons', int())
        self.left_trigger = kwargs.get('left_trigger', int())
        self.right_trigger = kwargs.get('right_trigger', int())
        self.left_stick_x = kwargs.get('left_stick_x', int())
        self.left_stick_y = kwargs.get('left_stick_y', int())
        self.right_stick_x = kwargs.get('right_stick_x', int())
        self.right_stick_y = kwargs.get('right_stick_y', int())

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
        if self.receiver_session != other.receiver_session:
            return False
        if self.session != other.session:
            return False
        if self.sequence != other.sequence:
            return False
        if self.disable_seq != other.disable_seq:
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
    def receiver_session(self):
        """Message field 'receiver_session'."""
        return self._receiver_session

    @receiver_session.setter
    def receiver_session(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'receiver_session' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'receiver_session' field must be an unsigned integer in [0, 18446744073709551615]"
        self._receiver_session = value

    @builtins.property
    def session(self):
        """Message field 'session'."""
        return self._session

    @session.setter
    def session(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'session' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'session' field must be an unsigned integer in [0, 18446744073709551615]"
        self._session = value

    @builtins.property
    def sequence(self):
        """Message field 'sequence'."""
        return self._sequence

    @sequence.setter
    def sequence(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'sequence' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'sequence' field must be an unsigned integer in [0, 18446744073709551615]"
        self._sequence = value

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

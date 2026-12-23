# generated from rosidl_generator_py/resource/_idl.py.em
# with input from input_interface:msg/EnableCommand.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_EnableCommand(type):
    """Metaclass of message 'EnableCommand'."""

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
            module = import_type_support('input_interface')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'input_interface.msg.EnableCommand')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__enable_command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__enable_command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__enable_command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__enable_command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__enable_command

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class EnableCommand(metaclass=Metaclass_EnableCommand):
    """Message class 'EnableCommand'."""

    __slots__ = [
        '_session',
        '_sequence',
        '_swerve_epoch',
        '_gimbal_epoch',
        '_arm_epoch',
        '_gantry_epoch',
    ]

    _fields_and_field_types = {
        'session': 'uint64',
        'sequence': 'uint64',
        'swerve_epoch': 'uint64',
        'gimbal_epoch': 'uint64',
        'arm_epoch': 'uint64',
        'gantry_epoch': 'uint64',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.session = kwargs.get('session', int())
        self.sequence = kwargs.get('sequence', int())
        self.swerve_epoch = kwargs.get('swerve_epoch', int())
        self.gimbal_epoch = kwargs.get('gimbal_epoch', int())
        self.arm_epoch = kwargs.get('arm_epoch', int())
        self.gantry_epoch = kwargs.get('gantry_epoch', int())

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
        if self.session != other.session:
            return False
        if self.sequence != other.sequence:
            return False
        if self.swerve_epoch != other.swerve_epoch:
            return False
        if self.gimbal_epoch != other.gimbal_epoch:
            return False
        if self.arm_epoch != other.arm_epoch:
            return False
        if self.gantry_epoch != other.gantry_epoch:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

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
    def swerve_epoch(self):
        """Message field 'swerve_epoch'."""
        return self._swerve_epoch

    @swerve_epoch.setter
    def swerve_epoch(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'swerve_epoch' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'swerve_epoch' field must be an unsigned integer in [0, 18446744073709551615]"
        self._swerve_epoch = value

    @builtins.property
    def gimbal_epoch(self):
        """Message field 'gimbal_epoch'."""
        return self._gimbal_epoch

    @gimbal_epoch.setter
    def gimbal_epoch(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'gimbal_epoch' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'gimbal_epoch' field must be an unsigned integer in [0, 18446744073709551615]"
        self._gimbal_epoch = value

    @builtins.property
    def arm_epoch(self):
        """Message field 'arm_epoch'."""
        return self._arm_epoch

    @arm_epoch.setter
    def arm_epoch(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'arm_epoch' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'arm_epoch' field must be an unsigned integer in [0, 18446744073709551615]"
        self._arm_epoch = value

    @builtins.property
    def gantry_epoch(self):
        """Message field 'gantry_epoch'."""
        return self._gantry_epoch

    @gantry_epoch.setter
    def gantry_epoch(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'gantry_epoch' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'gantry_epoch' field must be an unsigned integer in [0, 18446744073709551615]"
        self._gantry_epoch = value

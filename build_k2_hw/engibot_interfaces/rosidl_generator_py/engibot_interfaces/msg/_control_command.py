# generated from rosidl_generator_py/resource/_idl.py.em
# with input from engibot_interfaces:msg/ControlCommand.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ControlCommand(type):
    """Metaclass of message 'ControlCommand'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'MODE_DISABLED': 0,
        'MODE_HOLD': 1,
        'MODE_VELOCITY': 2,
        'MODE_GRAVITY': 3,
        'MODE_TELEOP': 4,
        'MODE_JOINT_FOLLOW': 5,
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
                'engibot_interfaces.msg.ControlCommand')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__control_command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__control_command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__control_command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__control_command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__control_command

            from geometry_msgs.msg import Twist
            if Twist.__class__._TYPE_SUPPORT is None:
                Twist.__class__.__import_type_support__()

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'MODE_DISABLED': cls.__constants['MODE_DISABLED'],
            'MODE_HOLD': cls.__constants['MODE_HOLD'],
            'MODE_VELOCITY': cls.__constants['MODE_VELOCITY'],
            'MODE_GRAVITY': cls.__constants['MODE_GRAVITY'],
            'MODE_TELEOP': cls.__constants['MODE_TELEOP'],
            'MODE_JOINT_FOLLOW': cls.__constants['MODE_JOINT_FOLLOW'],
        }

    @property
    def MODE_DISABLED(self):
        """Message constant 'MODE_DISABLED'."""
        return Metaclass_ControlCommand.__constants['MODE_DISABLED']

    @property
    def MODE_HOLD(self):
        """Message constant 'MODE_HOLD'."""
        return Metaclass_ControlCommand.__constants['MODE_HOLD']

    @property
    def MODE_VELOCITY(self):
        """Message constant 'MODE_VELOCITY'."""
        return Metaclass_ControlCommand.__constants['MODE_VELOCITY']

    @property
    def MODE_GRAVITY(self):
        """Message constant 'MODE_GRAVITY'."""
        return Metaclass_ControlCommand.__constants['MODE_GRAVITY']

    @property
    def MODE_TELEOP(self):
        """Message constant 'MODE_TELEOP'."""
        return Metaclass_ControlCommand.__constants['MODE_TELEOP']

    @property
    def MODE_JOINT_FOLLOW(self):
        """Message constant 'MODE_JOINT_FOLLOW'."""
        return Metaclass_ControlCommand.__constants['MODE_JOINT_FOLLOW']


class ControlCommand(metaclass=Metaclass_ControlCommand):
    """
    Message class 'ControlCommand'.

    Constants:
      MODE_DISABLED
      MODE_HOLD
      MODE_VELOCITY
      MODE_GRAVITY
      MODE_TELEOP
      MODE_JOINT_FOLLOW
    """

    __slots__ = [
        '_header',
        '_manager_session',
        '_sequence',
        '_authorization_generation',
        '_source',
        '_swerve_mode',
        '_chassis_twist',
        '_gimbal_mode',
        '_gimbal_yaw_rate',
        '_arm_mode',
        '_arm_twist',
        '_gantry_mode',
        '_gantry_vx',
        '_gantry_vy',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'manager_session': 'uint64',
        'sequence': 'uint64',
        'authorization_generation': 'uint64',
        'source': 'string',
        'swerve_mode': 'uint8',
        'chassis_twist': 'geometry_msgs/Twist',
        'gimbal_mode': 'uint8',
        'gimbal_yaw_rate': 'double',
        'arm_mode': 'uint8',
        'arm_twist': 'geometry_msgs/Twist',
        'gantry_mode': 'uint8',
        'gantry_vx': 'double',
        'gantry_vy': 'double',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint64'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Twist'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Twist'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.manager_session = kwargs.get('manager_session', int())
        self.sequence = kwargs.get('sequence', int())
        self.authorization_generation = kwargs.get('authorization_generation', int())
        self.source = kwargs.get('source', str())
        self.swerve_mode = kwargs.get('swerve_mode', int())
        from geometry_msgs.msg import Twist
        self.chassis_twist = kwargs.get('chassis_twist', Twist())
        self.gimbal_mode = kwargs.get('gimbal_mode', int())
        self.gimbal_yaw_rate = kwargs.get('gimbal_yaw_rate', float())
        self.arm_mode = kwargs.get('arm_mode', int())
        from geometry_msgs.msg import Twist
        self.arm_twist = kwargs.get('arm_twist', Twist())
        self.gantry_mode = kwargs.get('gantry_mode', int())
        self.gantry_vx = kwargs.get('gantry_vx', float())
        self.gantry_vy = kwargs.get('gantry_vy', float())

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
        if self.manager_session != other.manager_session:
            return False
        if self.sequence != other.sequence:
            return False
        if self.authorization_generation != other.authorization_generation:
            return False
        if self.source != other.source:
            return False
        if self.swerve_mode != other.swerve_mode:
            return False
        if self.chassis_twist != other.chassis_twist:
            return False
        if self.gimbal_mode != other.gimbal_mode:
            return False
        if self.gimbal_yaw_rate != other.gimbal_yaw_rate:
            return False
        if self.arm_mode != other.arm_mode:
            return False
        if self.arm_twist != other.arm_twist:
            return False
        if self.gantry_mode != other.gantry_mode:
            return False
        if self.gantry_vx != other.gantry_vx:
            return False
        if self.gantry_vy != other.gantry_vy:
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
    def manager_session(self):
        """Message field 'manager_session'."""
        return self._manager_session

    @manager_session.setter
    def manager_session(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'manager_session' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'manager_session' field must be an unsigned integer in [0, 18446744073709551615]"
        self._manager_session = value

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
    def authorization_generation(self):
        """Message field 'authorization_generation'."""
        return self._authorization_generation

    @authorization_generation.setter
    def authorization_generation(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'authorization_generation' field must be of type 'int'"
            assert value >= 0 and value < 18446744073709551616, \
                "The 'authorization_generation' field must be an unsigned integer in [0, 18446744073709551615]"
        self._authorization_generation = value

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
    def swerve_mode(self):
        """Message field 'swerve_mode'."""
        return self._swerve_mode

    @swerve_mode.setter
    def swerve_mode(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'swerve_mode' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'swerve_mode' field must be an unsigned integer in [0, 255]"
        self._swerve_mode = value

    @builtins.property
    def chassis_twist(self):
        """Message field 'chassis_twist'."""
        return self._chassis_twist

    @chassis_twist.setter
    def chassis_twist(self, value):
        if __debug__:
            from geometry_msgs.msg import Twist
            assert \
                isinstance(value, Twist), \
                "The 'chassis_twist' field must be a sub message of type 'Twist'"
        self._chassis_twist = value

    @builtins.property
    def gimbal_mode(self):
        """Message field 'gimbal_mode'."""
        return self._gimbal_mode

    @gimbal_mode.setter
    def gimbal_mode(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'gimbal_mode' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'gimbal_mode' field must be an unsigned integer in [0, 255]"
        self._gimbal_mode = value

    @builtins.property
    def gimbal_yaw_rate(self):
        """Message field 'gimbal_yaw_rate'."""
        return self._gimbal_yaw_rate

    @gimbal_yaw_rate.setter
    def gimbal_yaw_rate(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'gimbal_yaw_rate' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'gimbal_yaw_rate' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._gimbal_yaw_rate = value

    @builtins.property
    def arm_mode(self):
        """Message field 'arm_mode'."""
        return self._arm_mode

    @arm_mode.setter
    def arm_mode(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'arm_mode' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'arm_mode' field must be an unsigned integer in [0, 255]"
        self._arm_mode = value

    @builtins.property
    def arm_twist(self):
        """Message field 'arm_twist'."""
        return self._arm_twist

    @arm_twist.setter
    def arm_twist(self, value):
        if __debug__:
            from geometry_msgs.msg import Twist
            assert \
                isinstance(value, Twist), \
                "The 'arm_twist' field must be a sub message of type 'Twist'"
        self._arm_twist = value

    @builtins.property
    def gantry_mode(self):
        """Message field 'gantry_mode'."""
        return self._gantry_mode

    @gantry_mode.setter
    def gantry_mode(self, value):
        if __debug__:
            assert \
                isinstance(value, int), \
                "The 'gantry_mode' field must be of type 'int'"
            assert value >= 0 and value < 256, \
                "The 'gantry_mode' field must be an unsigned integer in [0, 255]"
        self._gantry_mode = value

    @builtins.property
    def gantry_vx(self):
        """Message field 'gantry_vx'."""
        return self._gantry_vx

    @gantry_vx.setter
    def gantry_vx(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'gantry_vx' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'gantry_vx' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._gantry_vx = value

    @builtins.property
    def gantry_vy(self):
        """Message field 'gantry_vy'."""
        return self._gantry_vy

    @gantry_vy.setter
    def gantry_vy(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'gantry_vy' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'gantry_vy' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._gantry_vy = value

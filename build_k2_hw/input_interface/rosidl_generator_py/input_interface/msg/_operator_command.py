# generated from rosidl_generator_py/resource/_idl.py.em
# with input from input_interface:msg/OperatorCommand.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_OperatorCommand(type):
    """Metaclass of message 'OperatorCommand'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
        'ARM_LOCK': 0,
        'ARM_GRAVITY': 1,
        'ARM_TELEOP': 2,
        'ARM_JOINT_FOLLOW': 3,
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
                'input_interface.msg.OperatorCommand')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__operator_command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__operator_command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__operator_command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__operator_command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__operator_command

            from geometry_msgs.msg import TwistStamped
            if TwistStamped.__class__._TYPE_SUPPORT is None:
                TwistStamped.__class__.__import_type_support__()

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
            'ARM_LOCK': cls.__constants['ARM_LOCK'],
            'ARM_GRAVITY': cls.__constants['ARM_GRAVITY'],
            'ARM_TELEOP': cls.__constants['ARM_TELEOP'],
            'ARM_JOINT_FOLLOW': cls.__constants['ARM_JOINT_FOLLOW'],
        }

    @property
    def ARM_LOCK(self):
        """Message constant 'ARM_LOCK'."""
        return Metaclass_OperatorCommand.__constants['ARM_LOCK']

    @property
    def ARM_GRAVITY(self):
        """Message constant 'ARM_GRAVITY'."""
        return Metaclass_OperatorCommand.__constants['ARM_GRAVITY']

    @property
    def ARM_TELEOP(self):
        """Message constant 'ARM_TELEOP'."""
        return Metaclass_OperatorCommand.__constants['ARM_TELEOP']

    @property
    def ARM_JOINT_FOLLOW(self):
        """Message constant 'ARM_JOINT_FOLLOW'."""
        return Metaclass_OperatorCommand.__constants['ARM_JOINT_FOLLOW']


class OperatorCommand(metaclass=Metaclass_OperatorCommand):
    """
    Message class 'OperatorCommand'.

    Constants:
      ARM_LOCK
      ARM_GRAVITY
      ARM_TELEOP
      ARM_JOINT_FOLLOW
    """

    __slots__ = [
        '_header',
        '_source',
        '_swerve_manual_control',
        '_gimbal_manual_control',
        '_arm_manual_control',
        '_gantry_manual_control',
        '_arm_mode',
        '_chassis_twist',
        '_arm_twist',
        '_gimbal_yaw_rate',
        '_gantry_vx_ratio',
        '_gantry_vy_ratio',
        '_sequence',
        '_swerve_epoch',
        '_gimbal_epoch',
        '_arm_epoch',
        '_gantry_epoch',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'source': 'string',
        'swerve_manual_control': 'boolean',
        'gimbal_manual_control': 'boolean',
        'arm_manual_control': 'boolean',
        'gantry_manual_control': 'boolean',
        'arm_mode': 'uint8',
        'chassis_twist': 'geometry_msgs/TwistStamped',
        'arm_twist': 'geometry_msgs/TwistStamped',
        'gimbal_yaw_rate': 'double',
        'gantry_vx_ratio': 'double',
        'gantry_vy_ratio': 'double',
        'sequence': 'uint64',
        'swerve_epoch': 'uint64',
        'gimbal_epoch': 'uint64',
        'arm_epoch': 'uint64',
        'gantry_epoch': 'uint64',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('uint8'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'TwistStamped'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'TwistStamped'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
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
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.source = kwargs.get('source', str())
        self.swerve_manual_control = kwargs.get('swerve_manual_control', bool())
        self.gimbal_manual_control = kwargs.get('gimbal_manual_control', bool())
        self.arm_manual_control = kwargs.get('arm_manual_control', bool())
        self.gantry_manual_control = kwargs.get('gantry_manual_control', bool())
        self.arm_mode = kwargs.get('arm_mode', int())
        from geometry_msgs.msg import TwistStamped
        self.chassis_twist = kwargs.get('chassis_twist', TwistStamped())
        from geometry_msgs.msg import TwistStamped
        self.arm_twist = kwargs.get('arm_twist', TwistStamped())
        self.gimbal_yaw_rate = kwargs.get('gimbal_yaw_rate', float())
        self.gantry_vx_ratio = kwargs.get('gantry_vx_ratio', float())
        self.gantry_vy_ratio = kwargs.get('gantry_vy_ratio', float())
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
        if self.header != other.header:
            return False
        if self.source != other.source:
            return False
        if self.swerve_manual_control != other.swerve_manual_control:
            return False
        if self.gimbal_manual_control != other.gimbal_manual_control:
            return False
        if self.arm_manual_control != other.arm_manual_control:
            return False
        if self.gantry_manual_control != other.gantry_manual_control:
            return False
        if self.arm_mode != other.arm_mode:
            return False
        if self.chassis_twist != other.chassis_twist:
            return False
        if self.arm_twist != other.arm_twist:
            return False
        if self.gimbal_yaw_rate != other.gimbal_yaw_rate:
            return False
        if self.gantry_vx_ratio != other.gantry_vx_ratio:
            return False
        if self.gantry_vy_ratio != other.gantry_vy_ratio:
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
    def swerve_manual_control(self):
        """Message field 'swerve_manual_control'."""
        return self._swerve_manual_control

    @swerve_manual_control.setter
    def swerve_manual_control(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'swerve_manual_control' field must be of type 'bool'"
        self._swerve_manual_control = value

    @builtins.property
    def gimbal_manual_control(self):
        """Message field 'gimbal_manual_control'."""
        return self._gimbal_manual_control

    @gimbal_manual_control.setter
    def gimbal_manual_control(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'gimbal_manual_control' field must be of type 'bool'"
        self._gimbal_manual_control = value

    @builtins.property
    def arm_manual_control(self):
        """Message field 'arm_manual_control'."""
        return self._arm_manual_control

    @arm_manual_control.setter
    def arm_manual_control(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'arm_manual_control' field must be of type 'bool'"
        self._arm_manual_control = value

    @builtins.property
    def gantry_manual_control(self):
        """Message field 'gantry_manual_control'."""
        return self._gantry_manual_control

    @gantry_manual_control.setter
    def gantry_manual_control(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'gantry_manual_control' field must be of type 'bool'"
        self._gantry_manual_control = value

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
    def chassis_twist(self):
        """Message field 'chassis_twist'."""
        return self._chassis_twist

    @chassis_twist.setter
    def chassis_twist(self, value):
        if __debug__:
            from geometry_msgs.msg import TwistStamped
            assert \
                isinstance(value, TwistStamped), \
                "The 'chassis_twist' field must be a sub message of type 'TwistStamped'"
        self._chassis_twist = value

    @builtins.property
    def arm_twist(self):
        """Message field 'arm_twist'."""
        return self._arm_twist

    @arm_twist.setter
    def arm_twist(self, value):
        if __debug__:
            from geometry_msgs.msg import TwistStamped
            assert \
                isinstance(value, TwistStamped), \
                "The 'arm_twist' field must be a sub message of type 'TwistStamped'"
        self._arm_twist = value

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
    def gantry_vx_ratio(self):
        """Message field 'gantry_vx_ratio'."""
        return self._gantry_vx_ratio

    @gantry_vx_ratio.setter
    def gantry_vx_ratio(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'gantry_vx_ratio' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'gantry_vx_ratio' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._gantry_vx_ratio = value

    @builtins.property
    def gantry_vy_ratio(self):
        """Message field 'gantry_vy_ratio'."""
        return self._gantry_vy_ratio

    @gantry_vy_ratio.setter
    def gantry_vy_ratio(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'gantry_vy_ratio' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'gantry_vy_ratio' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._gantry_vy_ratio = value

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

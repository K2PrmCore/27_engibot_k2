// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from input_interface:msg/OperatorCommand.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "input_interface/msg/detail/operator_command__struct.h"
#include "input_interface/msg/detail/operator_command__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool geometry_msgs__msg__twist_stamped__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * geometry_msgs__msg__twist_stamped__convert_to_py(void * raw_ros_message);
ROSIDL_GENERATOR_C_IMPORT
bool geometry_msgs__msg__twist_stamped__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * geometry_msgs__msg__twist_stamped__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool input_interface__msg__operator_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[54];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("input_interface.msg._operator_command.OperatorCommand", full_classname_dest, 53) == 0);
  }
  input_interface__msg__OperatorCommand * ros_message = _ros_message;
  {  // header
    PyObject * field = PyObject_GetAttrString(_pymsg, "header");
    if (!field) {
      return false;
    }
    if (!std_msgs__msg__header__convert_from_py(field, &ros_message->header)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // source
    PyObject * field = PyObject_GetAttrString(_pymsg, "source");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->source, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // swerve_manual_control
    PyObject * field = PyObject_GetAttrString(_pymsg, "swerve_manual_control");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->swerve_manual_control = (Py_True == field);
    Py_DECREF(field);
  }
  {  // gimbal_manual_control
    PyObject * field = PyObject_GetAttrString(_pymsg, "gimbal_manual_control");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->gimbal_manual_control = (Py_True == field);
    Py_DECREF(field);
  }
  {  // arm_manual_control
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_manual_control");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->arm_manual_control = (Py_True == field);
    Py_DECREF(field);
  }
  {  // gantry_manual_control
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_manual_control");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->gantry_manual_control = (Py_True == field);
    Py_DECREF(field);
  }
  {  // arm_mode
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_mode");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->arm_mode = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // chassis_twist
    PyObject * field = PyObject_GetAttrString(_pymsg, "chassis_twist");
    if (!field) {
      return false;
    }
    if (!geometry_msgs__msg__twist_stamped__convert_from_py(field, &ros_message->chassis_twist)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // arm_twist
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_twist");
    if (!field) {
      return false;
    }
    if (!geometry_msgs__msg__twist_stamped__convert_from_py(field, &ros_message->arm_twist)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // gimbal_yaw_rate
    PyObject * field = PyObject_GetAttrString(_pymsg, "gimbal_yaw_rate");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gimbal_yaw_rate = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // gantry_vx_ratio
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_vx_ratio");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gantry_vx_ratio = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // gantry_vy_ratio
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_vy_ratio");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->gantry_vy_ratio = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // sequence
    PyObject * field = PyObject_GetAttrString(_pymsg, "sequence");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sequence = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // swerve_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "swerve_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->swerve_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // gimbal_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "gimbal_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->gimbal_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // arm_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "arm_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->arm_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // gantry_epoch
    PyObject * field = PyObject_GetAttrString(_pymsg, "gantry_epoch");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->gantry_epoch = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * input_interface__msg__operator_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of OperatorCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("input_interface.msg._operator_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "OperatorCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  input_interface__msg__OperatorCommand * ros_message = (input_interface__msg__OperatorCommand *)raw_ros_message;
  {  // header
    PyObject * field = NULL;
    field = std_msgs__msg__header__convert_to_py(&ros_message->header);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "header", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // source
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->source.data,
      strlen(ros_message->source.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "source", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // swerve_manual_control
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->swerve_manual_control ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "swerve_manual_control", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gimbal_manual_control
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->gimbal_manual_control ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gimbal_manual_control", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_manual_control
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->arm_manual_control ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_manual_control", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_manual_control
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->gantry_manual_control ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_manual_control", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_mode
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->arm_mode);
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_mode", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // chassis_twist
    PyObject * field = NULL;
    field = geometry_msgs__msg__twist_stamped__convert_to_py(&ros_message->chassis_twist);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "chassis_twist", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_twist
    PyObject * field = NULL;
    field = geometry_msgs__msg__twist_stamped__convert_to_py(&ros_message->arm_twist);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_twist", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gimbal_yaw_rate
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gimbal_yaw_rate);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gimbal_yaw_rate", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_vx_ratio
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gantry_vx_ratio);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_vx_ratio", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_vy_ratio
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->gantry_vy_ratio);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_vy_ratio", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sequence
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->sequence);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sequence", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // swerve_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->swerve_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "swerve_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gimbal_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->gimbal_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gimbal_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // arm_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->arm_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "arm_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // gantry_epoch
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->gantry_epoch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "gantry_epoch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}

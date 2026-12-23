// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from engibot_interfaces:msg/KeyboardInput.idl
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
#include "engibot_interfaces/msg/detail/keyboard_input__struct.h"
#include "engibot_interfaces/msg/detail/keyboard_input__functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool engibot_interfaces__msg__keyboard_input__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[53];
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
    assert(strncmp("engibot_interfaces.msg._keyboard_input.KeyboardInput", full_classname_dest, 52) == 0);
  }
  engibot_interfaces__msg__KeyboardInput * ros_message = _ros_message;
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
  {  // is_online
    PyObject * field = PyObject_GetAttrString(_pymsg, "is_online");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->is_online = (Py_True == field);
    Py_DECREF(field);
  }
  {  // enabled
    PyObject * field = PyObject_GetAttrString(_pymsg, "enabled");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->enabled = (Py_True == field);
    Py_DECREF(field);
  }
  {  // sa
    PyObject * field = PyObject_GetAttrString(_pymsg, "sa");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sa = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // sc
    PyObject * field = PyObject_GetAttrString(_pymsg, "sc");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->sc = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // rocker_r
    PyObject * field = PyObject_GetAttrString(_pymsg, "rocker_r");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->rocker_r = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // rocker_r1
    PyObject * field = PyObject_GetAttrString(_pymsg, "rocker_r1");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->rocker_r1 = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // rocker_l
    PyObject * field = PyObject_GetAttrString(_pymsg, "rocker_l");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->rocker_l = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // rocker_l1
    PyObject * field = PyObject_GetAttrString(_pymsg, "rocker_l1");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->rocker_l1 = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // operation_seq
    PyObject * field = PyObject_GetAttrString(_pymsg, "operation_seq");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->operation_seq = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // disable_seq
    PyObject * field = PyObject_GetAttrString(_pymsg, "disable_seq");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->disable_seq = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // enable_seq
    PyObject * field = PyObject_GetAttrString(_pymsg, "enable_seq");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->enable_seq = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * engibot_interfaces__msg__keyboard_input__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of KeyboardInput */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("engibot_interfaces.msg._keyboard_input");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "KeyboardInput");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  engibot_interfaces__msg__KeyboardInput * ros_message = (engibot_interfaces__msg__KeyboardInput *)raw_ros_message;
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
  {  // is_online
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->is_online ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "is_online", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // enabled
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->enabled ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "enabled", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sa
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sa);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sa", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // sc
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->sc);
    {
      int rc = PyObject_SetAttrString(_pymessage, "sc", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // rocker_r
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->rocker_r);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rocker_r", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // rocker_r1
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->rocker_r1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rocker_r1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // rocker_l
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->rocker_l);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rocker_l", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // rocker_l1
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->rocker_l1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "rocker_l1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // operation_seq
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->operation_seq);
    {
      int rc = PyObject_SetAttrString(_pymessage, "operation_seq", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // disable_seq
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->disable_seq);
    {
      int rc = PyObject_SetAttrString(_pymessage, "disable_seq", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // enable_seq
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->enable_seq);
    {
      int rc = PyObject_SetAttrString(_pymessage, "enable_seq", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}

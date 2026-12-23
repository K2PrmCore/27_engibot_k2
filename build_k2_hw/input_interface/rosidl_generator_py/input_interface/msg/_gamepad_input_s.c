// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from input_interface:msg/GamepadInput.idl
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
#include "input_interface/msg/detail/gamepad_input__struct.h"
#include "input_interface/msg/detail/gamepad_input__functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool input_interface__msg__gamepad_input__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[48];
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
    assert(strncmp("input_interface.msg._gamepad_input.GamepadInput", full_classname_dest, 47) == 0);
  }
  input_interface__msg__GamepadInput * ros_message = _ros_message;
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
  {  // receiver_session
    PyObject * field = PyObject_GetAttrString(_pymsg, "receiver_session");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->receiver_session = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // session
    PyObject * field = PyObject_GetAttrString(_pymsg, "session");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->session = PyLong_AsUnsignedLongLong(field);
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
  {  // disable_seq
    PyObject * field = PyObject_GetAttrString(_pymsg, "disable_seq");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->disable_seq = PyLong_AsUnsignedLongLong(field);
    Py_DECREF(field);
  }
  {  // buttons
    PyObject * field = PyObject_GetAttrString(_pymsg, "buttons");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->buttons = (uint16_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // left_trigger
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_trigger");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_trigger = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // right_trigger
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_trigger");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_trigger = (uint8_t)PyLong_AsUnsignedLong(field);
    Py_DECREF(field);
  }
  {  // left_stick_x
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_stick_x");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_stick_x = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // left_stick_y
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_stick_y");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->left_stick_y = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // right_stick_x
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_stick_x");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_stick_x = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }
  {  // right_stick_y
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_stick_y");
    if (!field) {
      return false;
    }
    assert(PyLong_Check(field));
    ros_message->right_stick_y = (int16_t)PyLong_AsLong(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * input_interface__msg__gamepad_input__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of GamepadInput */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("input_interface.msg._gamepad_input");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "GamepadInput");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  input_interface__msg__GamepadInput * ros_message = (input_interface__msg__GamepadInput *)raw_ros_message;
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
  {  // receiver_session
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->receiver_session);
    {
      int rc = PyObject_SetAttrString(_pymessage, "receiver_session", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // session
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLongLong(ros_message->session);
    {
      int rc = PyObject_SetAttrString(_pymessage, "session", field);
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
  {  // buttons
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->buttons);
    {
      int rc = PyObject_SetAttrString(_pymessage, "buttons", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_trigger
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->left_trigger);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_trigger", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_trigger
    PyObject * field = NULL;
    field = PyLong_FromUnsignedLong(ros_message->right_trigger);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_trigger", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_stick_x
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->left_stick_x);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_stick_x", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_stick_y
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->left_stick_y);
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_stick_y", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_stick_x
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->right_stick_x);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_stick_x", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_stick_y
    PyObject * field = NULL;
    field = PyLong_FromLong(ros_message->right_stick_y);
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_stick_y", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}

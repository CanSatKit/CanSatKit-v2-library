// Minimal test framework for the CanSat Kit v2 library tests.
// ArduinoUnit and AUnit do not build on the arduino-pico core, this header
// provides the subset they used: test(name), assertEqual/True/False/Less/More,
// Test::out and Test::run(). Identical copies live in tests/first and tests/second.
#pragma once

#include <Arduino.h>

class Test {
 public:
  explicit Test(const char* name_) : name(name_), next(nullptr), failed(false) {
    // append to the list, keeps declaration order
    Test** slot = &first();
    while (*slot) {
      slot = &(*slot)->next;
    }
    *slot = this;
  }

  virtual void body() = 0;

  static Print* out;
  static Test* current;
  static int failures_outside_tests;

  // Runs one test per call, prints the summary once after the last one.
  static void run() {
    static Test* pending = first();
    static bool summary_printed = false;
    if (pending) {
      current = pending;
      out->print("Test ");
      out->print(current->name);
      out->println(" running");
      current->body();
      out->print("Test ");
      out->print(current->name);
      out->println(current->failed ? " failed." : " passed.");
      pending = pending->next;
      current = nullptr;
    } else if (!summary_printed) {
      int passed = 0, failed = 0, total = 0;
      for (Test* t = first(); t; t = t->next) {
        total++;
        (t->failed ? failed : passed)++;
      }
      // assertions outside a test (e.g. in setup()) count as one more failed test
      if (failures_outside_tests) {
        total++;
        failed++;
      }
      out->print("Test summary: ");
      out->print(passed);
      out->print(" passed, ");
      out->print(failed);
      out->print(" failed, and 0 skipped, out of ");
      out->print(total);
      out->println(" test(s).");
      summary_printed = true;
    }
  }

  template <typename A, typename B>
  static void fail(const char* file, int line, const char* a_str, const A& a, const char* op,
                   const char* b_str, const B& b) {
    if (current) {
      current->failed = true;
    } else {
      failures_outside_tests++;
    }
    out->print("Assertion failed: (");
    out->print(a_str);
    out->print("=");
    out->print(a);
    out->print(") ");
    out->print(op);
    out->print(" (");
    out->print(b_str);
    out->print("=");
    out->print(b);
    out->print("), file ");
    out->print(file);
    out->print(", line ");
    out->print(line);
    out->println(".");
  }

  const char* name;
  Test* next;
  bool failed;

 private:
  static Test*& first() {
    static Test* head = nullptr;
    return head;
  }
};

inline Print* Test::out = &Serial;
inline Test* Test::current = nullptr;
inline int Test::failures_outside_tests = 0;

#define test(name)                                   \
  class Test_##name : public Test {                  \
   public:                                           \
    Test_##name() : Test(#name) {}                   \
    void body() override;                            \
  } test_instance_##name;                            \
  void Test_##name::body()

#define CANSAT_ASSERT_OP(a, b, op)                                     \
  do {                                                                 \
    auto _cansat_a = (a);                                              \
    auto _cansat_b = (b);                                              \
    if (!(_cansat_a op _cansat_b)) {                                   \
      Test::fail(__FILE__, __LINE__, #a, _cansat_a, #op, #b, _cansat_b); \
      return;                                                          \
    }                                                                  \
  } while (0)

#define assertEqual(a, b) CANSAT_ASSERT_OP(a, b, ==)
#define assertNotEqual(a, b) CANSAT_ASSERT_OP(a, b, !=)
#define assertLess(a, b) CANSAT_ASSERT_OP(a, b, <)
#define assertMore(a, b) CANSAT_ASSERT_OP(a, b, >)
#define assertTrue(x) CANSAT_ASSERT_OP(static_cast<bool>(x), true, ==)
#define assertFalse(x) CANSAT_ASSERT_OP(static_cast<bool>(x), false, ==)

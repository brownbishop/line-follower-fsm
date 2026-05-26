#ifndef LINE_FSM_H
#define LINE_FSM_H
#ifndef FSM_SENSORS
#define FSM_SENSORS 8
#endif

#ifndef HISTORY_LEN
#define HISTORY_LEN 10
#endif

enum class State {
  INIT,
  NORMAL,
  ALL_LINE,
  NO_LINE,
  INVERTED,
  WIDE_L,
  WIDE_R,
  TWO_LINES,
  TOO_WIDE,
};

template <int N, int LINE_MAX_WIDTH> struct FSM {
  int sensor_values[N];
  int HIGH = 1;
  int LOW = 0;

  float kp;
  float kd;
  float base_velocity;
  float left_velocity;
  float right_velocity;

  const float center = (N - 1) * 500;
  float err;
  float errors[HISTORY_LEN];
  int errors_size;

  State state;
  State states[HISTORY_LEN];
  int states_len;

  void (*read_sensors)(int sensor_values[FSM_SENSORS]);
  void (*left_motor_pwm)(int speed);
  void (*right_motor_pwm)(int speed);

  FSM(float kp, float kd, float base_velocity,
      void (*read_sensors)(int[FSM_SENSORS]), void (*left_motor_pwm)(int),
      void (*right_motor_pwm)(int)) {

    this->kp = kp;
    this->kd = kd;
    this->base_velocity = base_velocity;
    this->err = 0;
    this->errors_size = 0;
    this->states_len = 0;
    this->state = State::INIT;
    this->read_sensors = read_sensors;
    this->left_motor_pwm = left_motor_pwm;
    this->right_motor_pwm = right_motor_pwm;
    this->left_velocity = 0;
    this->right_velocity = 0;
  }

  float compute_error() {
    // No validation is being done for situations where the line is lost for
    // example because those situations are handled by the state machine and
    // filtered out and dealing with them costs CPU cycles.
    float avg = 0;
    float sum = 0;

    for (int i = 0; i < N; i++) {
      avg += sensor_values[i] * i * 1000;
      sum += sensor_values[i];
    }
    return avg / sum - center;
  }

  float compute_pid() {
    float derivative = err - errors[errors_size - 1];
    return kp * err + kd * derivative;
  }

  State match_line() {
    int line_count = 0;
    int line_pixels = 0;
    int seg_start = -1;
    int seg_end = -1;

    for (int i = 0; i < N; i++) {
      if (sensor_values[i] == HIGH) {
        line_pixels++;

        if (seg_start == -1) {
          seg_start = i;
        } else {
          seg_end = i;
        }
      }

      if (seg_start != -1 && sensor_values[i] == LOW) {
        seg_start = -1;
        seg_end = -1;
        line_count++;
      }
    }

    if (seg_start != -1) {
      line_count++;
    }

    if (line_count == 0 && line_pixels == 0)
      return State::NO_LINE;

    if (line_pixels == N)
      return State::ALL_LINE;

    if (line_count > 1)
      return State::TWO_LINES;

    if (line_pixels > LINE_MAX_WIDTH) {
      if (sensor_values[0] == HIGH)
        return State::WIDE_L;
      if (sensor_values[N - 1] == HIGH)
        return State::WIDE_R;
      return State::TOO_WIDE;
    }

    return State::NORMAL;
  }

  void update() {
    read_sensors(sensor_values);
    push_to_vec<float>(errors, errors_size, err);
    push_to_vec<State>(states, states_len, state);
    err = compute_error();
    state = match_line();

    switch (state) {

    case State::TWO_LINES:
    case State::TOO_WIDE:
    case State::ALL_LINE: {
      right_motor_pwm(right_velocity);
      left_motor_pwm(left_velocity);
      break;
    }
    case State::WIDE_L:
    case State::WIDE_R:
    case State::NORMAL: {
      float velocity = compute_pid();
      left_velocity = base_velocity - velocity;
      right_velocity = base_velocity + velocity;
      left_motor_pwm(left_velocity);
      right_motor_pwm(right_velocity);
      break;
    }
    case State::NO_LINE: {
      // Search history for the last known valid line state/error
      bool found = false;
      float search_err = 0;
      State search_state = State::INIT;
      for (int i = states_len - 1; i >= 0; i--) {
        if (states[i] != State::NO_LINE && states[i] != State::INIT) {
          search_state = states[i];
          search_err = errors[i];
          found = true;
          break;
        }
      }
      if (!found) {
        // No valid state in history: look for the last non-zero error
        for (int i = errors_size - 1; i >= 0; i--) {
          if (errors[i] != 0.0f) {
            search_err = errors[i];
            found = true;
            break;
          }
        }

        if (search_err > 0) {
          left_velocity = base_velocity * 0.5f;
          right_velocity = base_velocity;
        } else {
          left_velocity = base_velocity;
          right_velocity = base_velocity * 0.5f;
        }
      } else if (search_state == State::WIDE_L || search_err < 0) {
        // Line was on the left: pivot left to reacquire
        left_velocity = base_velocity * 0.2f;
        right_velocity = base_velocity;
      } else {
        // Line was on the right: pivot right to reacquire
        left_velocity = base_velocity;
        right_velocity = base_velocity * 0.2f;
      }

      left_motor_pwm(left_velocity);
      right_motor_pwm(right_velocity);
      break;
    }
    }
  }

private:
  template <typename T> void push_to_vec(T vec[N], int &size, T value) {
    // the vector stores history with a fixed size window
    // when a new value is push an old value will be discarded if the size
    // exceeds maximum HISTORY_LEN
    if (size == HISTORY_LEN) {
      for (int i = 0; i < HISTORY_LEN - 1; i++) {
        vec[i] = vec[i + 1];
      }
      vec[HISTORY_LEN - 1] = value;
    } else {
      vec[size] = value;
      size++;
    }
  }
};
#endif // !LINE_FSM_H

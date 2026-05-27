#ifndef LINE_FSM_H
#define LINE_FSM_H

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

template <int N, int MAX_LINE_WIDTH> struct FSM {
  int sensor_values[N];
  int SENS_ON = 1;
  int SENS_OFF = 0;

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

  void (*read_sensors)(int sensor_values[N]);
  void (*left_motor_pwm)(int speed);
  void (*right_motor_pwm)(int speed);

  FSM(float kp, float kd, float base_velocity,
      void (*read_sensors)(int[N]), void (*left_motor_pwm)(int),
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
    float previous_err = errors_size > 0 ? errors[errors_size - 1] : 0.0f;
    float derivative = err - previous_err;
    return kp * err + kd * derivative;
  }

  State match_line() {
    int line_count = 0;
    int line_pixels = 0;
    int seg_start = -1;
    int seg_end = -1;

    for (int i = 0; i < N; i++) {
      if (sensor_values[i] == SENS_ON) {
        line_pixels++;

        if (seg_start == -1) {
          seg_start = i;
        } else {
          seg_end = i;
        }
      }

      if (seg_start != -1 && sensor_values[i] == SENS_OFF) {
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

    if (line_pixels > MAX_LINE_WIDTH) {
      if (sensor_values[0] == SENS_ON)
        return State::WIDE_L;
      if (sensor_values[N - 1] == SENS_ON)
        return State::WIDE_R;
      return State::TOO_WIDE;
    }

    return State::NORMAL;
  }

  void update() {
    read_sensors(sensor_values);
    push_to_vec<State>(states, states_len, state);
    state = match_line();

    switch (state) {
    case State::INIT: {
      left_velocity = 0;
      right_velocity = 0;
      left_motor_pwm(0);
      right_motor_pwm(0);
      break;
    }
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
      err = compute_error();
      float velocity = compute_pid();
      push_to_vec<float>(errors, errors_size, err);
      left_velocity = base_velocity - velocity;
      right_velocity = base_velocity + velocity;
      left_motor_pwm(left_velocity);
      right_motor_pwm(right_velocity);
      break;
    }
    case State::NO_LINE: {
      // Search state and error history independently: only line states can
      // calculate errors, so the two histories are not index-aligned.
      bool found_state = false;
      bool found_err = false;
      float search_err = 0;
      State search_state = State::INIT;
      for (int i = states_len - 1; i >= 0; i--) {
        if (states[i] == State::NORMAL || states[i] == State::WIDE_L ||
            states[i] == State::WIDE_R) {
          search_state = states[i];
          found_state = true;
          break;
        }
      }

      for (int i = errors_size - 1; i >= 0; i--) {
        if (errors[i] != 0.0f) {
          search_err = errors[i];
          found_err = true;
          break;
        }
      }

      if (found_state && search_state == State::WIDE_L) {
        // Line was on the left: pivot left to reacquire
        left_velocity = base_velocity * 0.2f;
        right_velocity = base_velocity;
      } else if (found_state && search_state == State::WIDE_R) {
        // Line was on the right: pivot right to reacquire
        left_velocity = base_velocity;
        right_velocity = base_velocity * 0.2f;
      } else if (found_state && found_err && search_err < 0) {
        left_velocity = base_velocity * 0.2f;
        right_velocity = base_velocity;
      } else if (found_state && found_err && search_err > 0) {
        left_velocity = base_velocity;
        right_velocity = base_velocity * 0.2f;
      } else if (found_err && search_err > 0) {
        left_velocity = base_velocity * 0.5f;
        right_velocity = base_velocity;
      } else {
        left_velocity = base_velocity;
        right_velocity = base_velocity * 0.5f;
      }

      left_motor_pwm(left_velocity);
      right_motor_pwm(right_velocity);
      break;
    }
    }
  }

private:
  template <typename T>
  void push_to_vec(T vec[HISTORY_LEN], int &size, T value) {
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

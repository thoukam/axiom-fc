CC      = gcc
CFLAGS  = -std=c99 -Wall -Wextra -Ifirmware/include -Isim
LDLIBS  = -lm

SRC     = firmware/src/axm_estimator.c firmware/src/axm_attitude_estimator.c firmware/src/axm_controller.c firmware/src/axm_mixer.c sim/axm_hal_sim.c sim/sim_main.c
TARGET  = axiom_sim
TEST_SRC = firmware/src/axm_estimator.c firmware/src/axm_attitude_estimator.c firmware/src/axm_controller.c firmware/src/axm_mixer.c sim/axm_hal_sim.c tests/test_controller.c tests/test_estimator.c tests/test_attitude_estimator.c tests/test_mixer.c
TEST_TARGET = test_axiom
HEADERS = firmware/include/axm_types.h firmware/include/axm_controller.h firmware/include/axm_estimator.h firmware/include/axm_attitude_estimator.h firmware/include/axm_mixer.h firmware/include/axm_hal.h sim/axm_hal_sim.h

all: $(TARGET)

$(TARGET): $(SRC) $(HEADERS)
	$(CC) $(CFLAGS) $(SRC) -o $(TARGET) $(LDLIBS)

$(TEST_TARGET): $(TEST_SRC) $(HEADERS)
	$(CC) $(CFLAGS) $(TEST_SRC) -o $(TEST_TARGET) $(LDLIBS)

run: $(TARGET)
	./$(TARGET)

test: $(TEST_TARGET)
	./$(TEST_TARGET)

clean:
	rm -f $(TARGET) $(TEST_TARGET)

.PHONY: all run test clean
.PHONY: all test rust cpp sim clean

all: test

rust:
	RUSTFLAGS="-D warnings" cargo test --all-targets
	RUSTFLAGS="-D warnings" cargo build --release

cpp:
	g++ -std=c++20 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -Icpp/include cpp/tests/test_pnt_core.cpp -o /tmp/test_pnt_core
	/tmp/test_pnt_core

sim:
	python3 verification/unified_pnt_math_sim_v2.py

test: rust cpp sim

clean:
	cargo clean
	rm -f /tmp/test_pnt_core

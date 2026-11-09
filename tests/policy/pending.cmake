# pending.cmake — placeholder for a test whose library files don't exist yet (see cad_add_test).
#
# Usage: cmake -DMESSAGE=<text> -P tests/policy/pending.cmake
# Always fails, printing MESSAGE, so an unfinished task is visible in every test run.
cmake_minimum_required(VERSION 3.21)
message(FATAL_ERROR "${MESSAGE}")

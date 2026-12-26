# Test the actual CLI writer, including creation of an output subdirectory.
set(csv "${CMAKE_CURRENT_BINARY_DIR}/test-output/ga_plain.csv")
execute_process(
    COMMAND "${CLI}" -i "${INPUT}" -s ga_plain --seed 17
        --ga-pop 1 --ga-gens 1 --ga-ls-budget 0 --export-convergence "${csv}"
    COMMAND_ERROR_IS_FATAL ANY
)
file(STRINGS "${csv}" lines)
list(GET lines 2 ga)
list(GET lines 3 columns)
list(GET lines -1 last)
if(NOT ga MATCHES "^# ga_seed=17, ga_pop=8, ga_gens=1, ga_ls=0, ga_ls_budget=0,")
    message(FATAL_ERROR "Unexpected GA settings: ${ga}")
endif()
if(NOT columns STREQUAL "algorithm,iteration,elapsed_ms,current_energy,best_energy"
   OR NOT last MATCHES "^\"GeneticAlgorithm\",1,")
    message(FATAL_ERROR "Unexpected convergence CSV: ${columns} / ${last}")
endif()

# Exercise the real CLI outside the data directory.
execute_process(COMMAND "${CLI}" -s nn --seed 4294967295 --w-base 1.5e1
    OUTPUT_VARIABLE output COMMAND_ERROR_IS_FATAL ANY)
if(NOT output MATCHES "W_base=15.0000")
    message(FATAL_ERROR "Unable to resolve built-in sample or parse scientific notation")
endif()

function(expect_rejected option value)
    execute_process(COMMAND "${CLI}" -s nn "${option}" "${value}"
        RESULT_VARIABLE rc ERROR_VARIABLE err OUTPUT_QUIET)
    if(rc EQUAL 0 OR NOT err MATCHES "${option}")
        message(FATAL_ERROR "Expected rejection of ${option} ${value}, got ${err}")
    endif()
endfunction()
expect_rejected(--w-base 15abc)
expect_rejected(--w-base inf)
expect_rejected(--threshold -1)
expect_rejected(--seed -1)
expect_rejected(--seed 4294967296)
expect_rejected(--sa-iters 0)
expect_rejected(--sa-restarts 1x)
expect_rejected(--ga-pop 2147483647)
expect_rejected(--ga-gens 0)
expect_rejected(--ga-ls-budget -1)

if(NOT output MATCHES "Reference: best in this run" OR NOT output MATCHES "Gap")
    message(FATAL_ERROR "Heuristic results must be labeled relative to this run")
endif()
execute_process(COMMAND "${CLI}" -s dp
    OUTPUT_VARIABLE exact COMMAND_ERROR_IS_FATAL ANY)
if(NOT exact MATCHES "Reference: exact optimum" OR NOT exact MATCHES "Error")
    message(FATAL_ERROR "DP should report an exact reference")
endif()

execute_process(COMMAND "${CLI}" -i data/extreme_cases/zero_energy.csv -s dp
    OUTPUT_VARIABLE zero COMMAND_ERROR_IS_FATAL ANY)
if(NOT zero MATCHES "BitmaskDP +0.0000 +--")
    message(FATAL_ERROR "A zero reference must not produce a percentage")
endif()
execute_process(COMMAND "${CLI}" --run-comparisons output --seed 1
    RESULT_VARIABLE rc ERROR_VARIABLE err OUTPUT_QUIET)
if(rc EQUAL 0 OR NOT err MATCHES "fixed settings")
    message(FATAL_ERROR "Comparison runs must not silently ignore a user-defined seed")
endif()

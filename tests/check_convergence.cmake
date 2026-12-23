# Test the actual CLI writer, including creation of an output subdirectory.
set(csv "${CMAKE_CURRENT_BINARY_DIR}/test-output/ga_plain.csv")
execute_process(
    COMMAND "${CLI}" -i "${INPUT}" -s ga_plain --seed 17
        --ga-pop 1 --ga-gens 0 --ga-ls-budget -1 --export-convergence "${csv}"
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

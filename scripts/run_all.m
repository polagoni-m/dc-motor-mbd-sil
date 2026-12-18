function run_all()
%RUN_ALL Full MATLAB-side pipeline (run from the repository root):
%   matlab -batch "addpath('scripts'); run_all"
%   1. record environment      -> results/environment_matlab.json
%   2. build models from .m    -> build/models/*.slx
%   3. closed-loop MIL tests   -> results/mil_results.json
%   4. open-loop MIL reference -> build/b2b/*.csv, results/mil_openloop_consistency.json
%   5. Simulink Coverage       -> results/coverage.json
%   6. Embedded Coder codegen  -> build/codegen/, results/codegen.json
%   7. Simulink SIL mode B2B   -> results/sil_mode_b2b.json (needs a C compiler
%      selected in MATLAB, e.g. MinGW-w64 via MW_MINGW64_LOC + mex -setup C)
%   8. Model Advisor           -> results/model_advisor.json
%   Then run `bash sil/run_sil.sh` (Linux/WSL) and `python3 tools/make_report.py`.
record_environment();
build_models();
r = run_mil_tests();
run_b2b_mil();
run_coverage();
run_codegen();
run_sil_mode_b2b();
run_model_advisor();
bdclose('all');
if r.failed > 0
    error('run_all:milFailed', '%d MIL tests failed', r.failed);
end
end

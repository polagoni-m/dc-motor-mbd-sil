function apply_hism_settings(mdl)
%APPLY_HISM_SETTINGS Configuration settings recommended by the Model Advisor
%   high-integrity checks (mathworks.hism.*) for MotorCtrl. Diagnostics are
%   raised to errors so that problems stop the simulation/build instead of
%   scrolling past as warnings.
s = {
    % solver / sample time (hisl_0043, hisl_0044)
    'ArtificialAlgebraicLoopMsg', 'error'; 'BlockPriorityViolationMsg', 'error';
    'SolverPrmCheckMsg', 'error'; 'StateNameClashWarn', 'warning';
    'InheritedTsInSrcMsg', 'error'; 'SigSpecEnsureSampleTimeMsg', 'error';
    'TasksWithSamePriorityMsg', 'error'; 'UnknownTsInhSupMsg', 'error';
    % data store (hisl_0013)
    'ReadBeforeWriteMsg', 'EnableAllAsError'; 'WriteAfterReadMsg', 'EnableAllAsError';
    'WriteAfterWriteMsg', 'EnableAllAsError'; 'UniqueDataStoreMsg', 'error';
    % saving / libraries (hisl_0036)
    'SaveWithDisabledLinksMsg', 'error'; 'SaveWithParameterizedLinksMsg', 'error';
    % model referencing (hisl_0037, hisl_0310)
    'ModelReferenceIOMismatchMessage', 'error'; 'ModelReferenceDataLoggingMessage', 'error';
    % code generation (hisl_0038, 0039, 0047, 0048, 0052, 0053)
    'LifeSpan', 'inf';
    'RemoveRootLevelIOMemoryZeroInit', 'off'; 'RemoveInternalMemoryZeroInit', 'off';
    'EfficientFloat2IntCast', 'on';
    'ReqsInCode', 'on'; 'StateflowObjectComments', 'on'; 'MATLABSourceComments', 'on';
    'IncludeMdlTerminateFcn', 'off'; 'SuppressErrorStatus', 'on';
    'ParenthesesLevel', 'Maximum'; 'PreserveExpressionOrder', 'on';
    % compatibility / parameters / debugging (hisl_0301, 0302, 0305)
    'SFcnCompatibilityMsg', 'error'; 'ParameterUnderflowMsg', 'error';
    'ParameterPrecisionLossMsg', 'error'; 'AssertControl', 'DisableAll';
    % connectivity / buses (hisl_0306, hisl_0307)
    'SignalLabelMismatchMsg', 'error'; 'UnconnectedInputMsg', 'error';
    'UnconnectedOutputMsg', 'error'; 'UnconnectedLineMsg', 'error';
    'RootOutportRequireBusObject', 'error'; 'BusObjectLabelMismatch', 'error';
    'StrictBusMsg', 'ErrorOnBusTreatedAsVector'; 'NonBusSignalsTreatedAsBus', 'error';
    % type conversions (hisl_0309)
    'UnnecessaryDatatypeConvMsg', 'warning'; 'VectorMatrixConversionMsg', 'error';
    % Stateflow (hisl_0311)
    'SFInvalidInputDataAccessInChartInitDiag', 'error';
    'SFTransitionOutsideNaturalParentDiag', 'error';
    'SFUnreachableExecutionPathDiag', 'error';
    'SFUndirectedBroadcastEventsDiag', 'error';
    'SFTransitionActionBeforeConditionDiag', 'error';
    'SFTemporalDelaySmallerThanSampleTimeDiag', 'error';
    'SFSelfTransitionDiag', 'error';
    'SFExecutionAtInitializationDiag', 'error';
    % signal data (hisl_0314, hisf_0011)
    'CheckMatrixSingularityMsg', 'error'; 'UnderSpecifiedDataTypeMsg', 'error';
    'IntegerOverflowMsg', 'error'; 'IntegerSaturationMsg', 'error';
    'SignalInfNanChecking', 'error'; 'SignalRangeChecking', 'error';
    % variants (hisl_0074)
    'VariantConditionMismatch', 'error';
};
for k = 1:size(s, 1)
    try
        set_param(mdl, s{k,1}, s{k,2});
    catch err
        warning('apply_hism_settings:skip', '%s: %s', s{k,1}, err.message);
    end
end
end

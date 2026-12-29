namespace KerbalStarTracker
{
    public sealed partial class ModuleKSTOpticalTracker
    {
        private bool dashboardHidePreview;
        [KSPEvent(guiActive=true,guiName="Show live camera preview",active=true)]
        public void ShowDashboardCameraPreview(){if(panelOpen)dashboardHidePreview=false;}
        // Use the same state transitions and busy guards as DrawEstimatorControls.
        // The camera's existing image window and coroutine remain authoritative.
        internal void DashboardOpticalControls(KSTDashboardUI ui,bool editable)
        {
            ui.Section("Imaging and optical tracking");
            ui.Row("Camera",panelOpen?"Open":"Closed");
            ui.Row("Optical worker",Busy?"Processing":imageValid?"Image available":"Waiting for image");
            if(ui.Button(panelOpen?"Close camera / stop imaging":"Open camera",editable))
                ToggleCamera();
            if(ui.Toggle("Show camera preview window",!dashboardHidePreview,panelOpen))
                dashboardHidePreview=!dashboardHidePreview;
            bool idle=editable&&panelOpen&&!Busy&&!savePending&&!solveNext;
            if(ui.Toggle("Live optical attitude",autoSolve,editable&&panelOpen)) autoSolve=!autoSolve;
            if(ui.Toggle("Tracking / automatic reacquisition",trackingEnabled,idle))
            {trackingEnabled=!trackingEnabled;history=null;assistedSinceBlind=0;roiSinceFull=0;}
            if(ui.Toggle("MEKF-assisted matching",mekfAssistEnabled,idle))
            {mekfAssistEnabled=!mekfAssistEnabled;assistedSinceBlind=0;roiSinceFull=0;}
            if(ui.Toggle("Predictive ROI",roiEnabled,idle))
            {roiEnabled=!roiEnabled;roiSinceFull=0;}
            if(ui.Toggle("Compare ROI with full frame",roiCompareFullFrame,idle))roiCompareFullFrame=!roiCompareFullFrame;
            if(ui.Button("Solve next frame",idle&&imageValid))solveNext=true;
            if(ui.Button("Force lost-in-space acquisition",idle&&imageValid))
            {history=null;forceBlindNext=true;solveNext=true;}
            ui.Section("Optical logging");
            if(ui.Toggle("Log completed optical estimates",logLiveMeasurements,panelOpen&&!Busy&&!savePending&&!solveNext))
            {logLiveMeasurements=!logLiveMeasurements;liveLogPath=null;}
            if(ui.Toggle("Save ground-truth sidecar (validation only)",saveGroundTruth,editable&&panelOpen))
                saveGroundTruth=!saveGroundTruth;
            if(ui.Button("Save PNG + solve",idle&&imageValid)){saveEstimatePending=true;savePending=true;}
            ui.Note("Hiding the preview does not stop imaging or optical navigation. Closing the camera does.");
        }
    }
}

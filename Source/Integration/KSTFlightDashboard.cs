using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;
using KSP.UI.Screens;

namespace KerbalStarTracker
{
    [KSPAddon(KSPAddon.Startup.Flight,false)]
    public sealed class KSTFlightDashboard : MonoBehaviour
    {
        private static KSTFlightDashboard instance;
        private const string InputLock="KerbalStarTracker.DashboardNumericInput";
        private ApplicationLauncherButton toolbar;
        private Texture2D generatedIcon;
        private bool mainOpen,hardwareOpen,hidden,locked,resetFocus;
        private Rect mainRect=new Rect(64,82,820,660),hardwareRect=new Rect(115,115,620,580);
        private Vector2 mainScroll,hardwareScroll;
        private int tab;
        private KSTDashboardUI ui;
        private Vessel active;
        private readonly List<ModuleKSTAttitudeController> controllers=new List<ModuleKSTAttitudeController>();
        private readonly List<PartModule> devices=new List<PartModule>();
        private PartModule selectedDevice;
        private float nextScan;
        private string notice="";
        private static readonly string[] tabs={"Overview","Attitude","Orbit / node","Mission","Modes / logs","Telemetry"};

        public static void Open(Vessel v)
        {
            if(instance==null||v==null||v!=FlightGlobals.ActiveVessel)return;
            instance.Show();
        }
        private void Awake()
        {
            instance=this;
            GameEvents.onGUIApplicationLauncherReady.Add(AddToolbar);
            GameEvents.onGUIApplicationLauncherDestroyed.Add(RemoveToolbar);
            GameEvents.onHideUI.Add(HideUI);
            GameEvents.onShowUI.Add(ShowUI);
            AddToolbar();
        }
        private void AddToolbar()
        {
            if(toolbar!=null||!ApplicationLauncher.Ready||ApplicationLauncher.Instance==null)return;
            Texture icon=GameDatabase.Instance.GetTexture("KerbalStarTracker/Textures/KSTDashboard",false);
            if(icon==null)
            {
                // Self-contained fallback if the optional PNG was not installed.
                if(generatedIcon==null)
                {
                    generatedIcon=new Texture2D(38,38,TextureFormat.RGBA32,false);
                    for(int y=0;y<38;y++)for(int x=0;x<38;x++)
                    {
                        int dx=x-19,dy=y-19;float r=Mathf.Sqrt(dx*dx+dy*dy);
                        bool star=(Math.Abs(dx)<2&&Math.Abs(dy)<9)||(Math.Abs(dy)<2&&Math.Abs(dx)<9);
                        generatedIcon.SetPixel(x,y,star?Color.white:Math.Abs(r-14)<1.3f?new Color(.3f,.84f,1):new Color(.07f,.13f,.22f,r<17?1:0));
                    }
                    generatedIcon.Apply();
                }
                icon=generatedIcon;
            }
            toolbar=ApplicationLauncher.Instance.AddModApplication(Show,CloseAll,null,null,null,null,
                ApplicationLauncher.AppScenes.FLIGHT|ApplicationLauncher.AppScenes.MAPVIEW,icon);
            if(mainOpen||hardwareOpen)toolbar.SetTrue(false);
        }
        private void RemoveToolbar()
        {
            if(toolbar!=null&&ApplicationLauncher.Instance!=null)
                ApplicationLauncher.Instance.RemoveModApplication(toolbar);
            toolbar=null;
        }
        private void Show()
        {
            mainOpen=true;nextScan=0;resetFocus=true;
            if(toolbar!=null)toolbar.SetTrue(false);
        }
        private void CloseAll()
        {
            mainOpen=hardwareOpen=false;ReleaseInput();
            if(ui!=null)ui.CancelConfirmation();
            if(toolbar!=null)toolbar.SetFalse(false);
        }
        private void HideUI(){hidden=true;ReleaseInput();}
        private void ShowUI(){hidden=false;}
        internal static void ReleaseNumericInput(){if(instance!=null)instance.ReleaseInput();}
        private void ReleaseInput()
        {
            if(locked){InputLockManager.RemoveControlLock(InputLock);locked=false;}
        }
        private void OnDisable(){ReleaseInput();}
        private void OnDestroy()
        {
            ReleaseInput();
            GameEvents.onGUIApplicationLauncherReady.Remove(AddToolbar);
            GameEvents.onGUIApplicationLauncherDestroyed.Remove(RemoveToolbar);
            GameEvents.onHideUI.Remove(HideUI);GameEvents.onShowUI.Remove(ShowUI);
            RemoveToolbar();
            if(ui!=null)ui.Dispose();
            if(generatedIcon!=null)Destroy(generatedIcon);
            if(instance==this)instance=null;
        }
        // The launcher can initialize before or after this component. Only
        // retry creation when absent, without adding duplicate buttons.
        private void Update()
        {
            if(toolbar==null&&ApplicationLauncher.Ready)AddToolbar();
            Vessel v=FlightGlobals.ActiveVessel;
            if(v!=active)
            {
                active=v;controllers.Clear();devices.Clear();selectedDevice=null;notice="";
                if(ui!=null)ui.ResetDrafts();resetFocus=true;ReleaseInput();nextScan=0;
                mainScroll=hardwareScroll=Vector2.zero;
            }
            // Sample the independent MEKF display stream even when the controller
            // is disarmed. Recording is opt-in, and does not call DrainGyro.
            foreach(var d in devices)
            {var c=d as ModuleKSTAttitudeComputer;if(Live(c))c.DashboardSampleNavigation();}
            if(!mainOpen&&!hardwareOpen){ReleaseInput();return;}
            if(Time.realtimeSinceStartup>=nextScan)
            {
                nextScan=Time.realtimeSinceStartup+.5f;Scan();
            }
            if(hidden||!SafeNumericInput())ReleaseInput();
        }
        private void Scan()
        {
            controllers.Clear();devices.Clear();
            if(active==null||!active.loaded)return;
            foreach(Part p in active.parts)foreach(PartModule m in p.Modules)
            {
                if(m is ModuleKSTAttitudeController)controllers.Add((ModuleKSTAttitudeController)m);
                if(m is ModuleKSTAttitudeComputer||m is ModuleKSTGyroscope||
                    m is ModuleKSTOpticalTracker||m is ModuleKSTPreflightAlignment)devices.Add(m);
            }
            devices.Sort((a,b)=>{
                int order=DeviceKind(a).CompareTo(DeviceKind(b));
                if(order!=0)return order;
                return a.part.flightID.CompareTo(b.part.flightID);
            });
            if(selectedDevice==null||!devices.Contains(selectedDevice))
            {selectedDevice=devices.Count>0?devices[0]:null;hardwareScroll=Vector2.zero;}
        }
        private bool Live(PartModule m)
        {return m!=null&&active!=null&&active==FlightGlobals.ActiveVessel&&m.vessel==active&&active.loaded;}
        private bool ControllerBusy()
        {foreach(var c in controllers)if(Live(c)&&c.DashboardBusy)return true;return false;}
        private bool CalibrationBusy()
        {
            foreach(var d in devices)
            {var c=d as ModuleKSTAttitudeComputer;if(Live(c)&&c.DashboardCalibrationBusy)return true;}
            return false;
        }
        private bool SafeNumericInput()
        {
            return active!=null&&active==FlightGlobals.ActiveVessel&&!active.packed&&
                Math.Abs(TimeWarp.CurrentRate-1)<.001&&!ControllerBusy()&&!CalibrationBusy();
        }
        private bool HardwareEditable()
        {return SafeNumericInput()&&!ControllerBusy();}
        private static int DeviceKind(PartModule m)
        {return m is ModuleKSTAttitudeComputer?0:m is ModuleKSTGyroscope?1:m is ModuleKSTOpticalTracker?2:3;}
        private static string DeviceName(PartModule m)
        {
            string type=m is ModuleKSTAttitudeComputer?"MEKF":m is ModuleKSTGyroscope?"Gyro":m is ModuleKSTOpticalTracker?"Star tracker":"Mount prior";
            string title=m.part.partInfo==null?m.part.name:m.part.partInfo.title;
            return type+" | "+title+" #"+m.part.flightID;
        }
        private static Rect Fit(Rect r,float w,float h)
        {
            r.width=Mathf.Min(w,Mathf.Max(360,Screen.width-30));
            r.height=Mathf.Min(h,Mathf.Max(280,Screen.height-85));
            r.x=Mathf.Clamp(r.x,0,Mathf.Max(0,Screen.width-r.width));
            r.y=Mathf.Clamp(r.y,0,Mathf.Max(0,Screen.height-r.height));
            return r;
        }
        private void OnGUI()
        {
            if(hidden||(!mainOpen&&!hardwareOpen)||!HighLogic.LoadedSceneIsFlight)return;
            if(ui==null)ui=new KSTDashboardUI();
            if(resetFocus){GUI.FocusControl("");resetFocus=false;}
            mainRect=Fit(mainRect,820,660);hardwareRect=Fit(hardwareRect,650,610);
            // Window IDs come from this scene-local object, never a fixed
            // module ID shared with other mod windows.
            int id=GetInstanceID();
            if(mainOpen)mainRect=GUILayout.Window(id,mainRect,DrawMain,"KerbalStarTracker  |  Flight controller",ui.Window,
                GUILayout.Width(mainRect.width),GUILayout.Height(mainRect.height));
            if(hardwareOpen)hardwareRect=GUILayout.Window(id+1,hardwareRect,DrawHardware,"KerbalStarTracker  |  Sensors & calibration",ui.Window,
                GUILayout.Width(hardwareRect.width),GUILayout.Height(hardwareRect.height));
            // Never suppress pilot input during a maneuver, armed wait,
            // mission coast, suspended mission or driven calibration. Only
            // suppress ship keybindings while editing a disarmed number.
            if(SafeNumericInput()&&ui.EditingNumber)
            {if(!locked){InputLockManager.SetControlLock(ControlTypes.ALL_SHIP_CONTROLS,InputLock);locked=true;}}
            else ReleaseInput();
            if(!mainOpen&&!hardwareOpen)CloseAll();
        }
        private void DrawMain(int id)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(active==null?"No active spacecraft":active.vesselName,ui.Heading,GUILayout.ExpandWidth(true));
            if(ui.Button("Hardware",true))hardwareOpen=!hardwareOpen;
            if(ui.Button("Close",true)){mainOpen=false;ui.CancelConfirmation();ReleaseInput();}
            GUILayout.EndHorizontal();
            if(controllers.Count==1&&Live(controllers[0]))
            {
                var c=controllers[0];
                GUILayout.BeginHorizontal();
                GUILayout.BeginVertical(GUILayout.ExpandWidth(true));
                ui.Alert(c.controllerStatus,KSTDashboardUI.StatusSeverity(c.controllerStatus));
                if(c.DashboardMissionPending)ui.Alert(c.missionStatus,KSTDashboardUI.StatusSeverity(c.missionStatus));
                GUILayout.EndVertical();
                if(ui.Button(c.DashboardMissionPending?"ABORT MISSION":"DISENGAGE",c.DashboardBusy,true))
                {
                    ReleaseInput();
                    if(c.DashboardMissionPending)c.AbortOrbitMission();else c.Disengage();
                    ui.CancelConfirmation();
                }
                GUILayout.EndHorizontal();
                for(int i=0;i<tabs.Length;i++)
                {
                    if(i%3==0)GUILayout.BeginHorizontal();
                    if(ui.Choice(tabs[i],tab==i,true)){tab=i;mainScroll=Vector2.zero;ui.CancelConfirmation();}
                    if(i%3==2)GUILayout.EndHorizontal();
                }
                mainScroll=GUILayout.BeginScrollView(mainScroll,GUILayout.ExpandHeight(true),GUILayout.ExpandWidth(true));
                c.DashboardDraw(ui,tab);
                GUILayout.EndScrollView();
            }
            else
            {
                ui.Alert(controllers.Count>1?"Multiple controllers detected. Use part controls to resolve the conflict.":"No KST attitude controller on the active spacecraft.",1);
                ui.Note("The Hardware window can still operate supported sensors.");
                GUILayout.FlexibleSpace();
            }
            GUI.DragWindow(new Rect(0,0,mainRect.width,26));
        }
        private void DrawHardware(int id)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(active==null?"No active spacecraft":active.vesselName,ui.Heading,GUILayout.ExpandWidth(true));
            if(ui.Button("Controller",true))mainOpen=true;
            if(ui.Button("Close",true)){hardwareOpen=false;ui.CancelConfirmation();ReleaseInput();}
            GUILayout.EndHorizontal();
            bool editable=HardwareEditable();
            bool calibration=CalibrationBusy();
            if(ControllerBusy())ui.Alert("Controller or mission owns authority. Sensor-changing commands locked; logs still available.",1);
            else if(calibration)ui.Alert("Mount calibration in progress. Finish or cancel before changing sensor settings.",1);
            if(devices.Count==0)ui.Note("No supported KST sensor or preflight modules found.");
            // Scroll device selector too, so multiple-camera craft fit.
            hardwareScroll=GUILayout.BeginScrollView(hardwareScroll,GUILayout.ExpandHeight(true),GUILayout.ExpandWidth(true));
            ui.Section("Active vessel hardware");
            foreach(var d in devices)
            {
                if(!Live(d))continue;
                if(ui.Choice(DeviceName(d),selectedDevice==d,true))
                {selectedDevice=d;ui.CancelConfirmation();notice="";}
            }
            if(!string.IsNullOrEmpty(notice))ui.Alert(notice,3);
            if(Live(selectedDevice))DrawDevice(selectedDevice,editable,calibration);
            GUILayout.EndScrollView();
            GUI.DragWindow(new Rect(0,0,hardwareRect.width,26));
        }
        private void DrawDevice(PartModule m,bool editable,bool calibration)
        {
            ui.Section("Status — "+DeviceName(m));
            // Use public KSP flight-display fields as-is, not a second estimate.
            // Only read metadata from the allowlisted KST module types.
            foreach(FieldInfo f in m.GetType().GetFields(BindingFlags.Public|BindingFlags.Instance))
            {
                if(!Attribute.IsDefined(f,typeof(KSPField)))continue;
                BaseField field=m.Fields[f.Name];if(field==null||!field.guiActive)continue;
                object value=f.GetValue(m);ui.Row(field.guiName,value==null?"--":value.ToString()+field.guiUnits,true);
            }
            var optical=m as ModuleKSTOpticalTracker;
            if(optical!=null)optical.DashboardOpticalControls(ui,editable);
            var gyro=m as ModuleKSTGyroscope;
            var computer=m as ModuleKSTAttitudeComputer;
            if(gyro!=null)ui.Check("Gyroscope",gyro.gyroEnabled,gyro.gyroEnabled?"Enabled":"Disabled");
            if(computer!=null)
            {
                ui.Check("MEKF",computer.fusionEnabled,computer.fusionEnabled?"Enabled":"Disabled");
                ui.Section("Calibration planner mode");
                ui.Mode("Mount calibration planner",()=>computer.handEyePlannerMode==0?"OFF":computer.handEyePlannerMode==1?"SHADOW":"ACTIVE",editable,computer.CycleHandEyePlanner);
                if(ui.Button("Cancel gyro / camera mounting calibration",computer.DashboardCalibrationBusy&&!ControllerBusy(),true))
                    computer.DashboardCancelCalibration();
            }
            ui.Section("Commands");
            DrawDeviceEvents(m,editable,calibration,false);
            ui.Section("Logging");
            if(gyro!=null)ui.Row("Gyro validation CSV",gyro.logGyroTruth?"ON":"OFF");
            if(computer!=null)
            {
                ui.Row("MEKF CSV",computer.logFusion?"ON":"OFF");
                if(ui.Toggle("Hand-eye calibration CSV (next run)",computer.handEyeLog,editable))computer.handEyeLog=!computer.handEyeLog;
                if(ui.Toggle("Mount planner CSV (next run)",computer.handEyePlannerLog,editable))computer.handEyePlannerLog=!computer.handEyePlannerLog;
            }
            DrawDeviceEvents(m,editable,calibration,true);
            if(computer!=null)ui.DrawTelemetry(computer.DashboardNavHistory,Planetarium.GetUniversalTime(),true,true);
        }
        private void DrawDeviceEvents(PartModule m,bool editable,bool calibration,bool logs)
        {
            // Call registered PAW events, respecting their current active and
            // guiActive state. No arbitrary private method invocation.
            foreach(MethodInfo method in m.GetType().GetMethods(BindingFlags.Public|BindingFlags.Instance))
            {
                if(!Attribute.IsDefined(method,typeof(KSPEvent))||method.GetParameters().Length!=0)continue;
                BaseEvent e=m.Events[method.Name];if(e==null||!e.guiActive)continue;
                if(m is ModuleKSTOpticalTracker&&(method.Name=="ToggleCamera"||method.Name=="ShowDashboardCameraPreview"))continue;
                if(m is ModuleKSTAttitudeComputer&&method.Name=="CycleHandEyePlanner")continue;
                string label=e.guiName??method.Name;
                bool isLog=label.IndexOf("log",StringComparison.OrdinalIgnoreCase)>=0;
                if(isLog!=logs)continue;
                bool cancel=method.Name.StartsWith("Cancel",StringComparison.Ordinal);
                bool fit=method.Name=="FitGyroMountCalibration";
                bool allowed=Live(m)&&!active.packed&&Math.Abs(TimeWarp.CurrentRate-1)<.001&&e.active&&
                    (logs||editable||(!ControllerBusy()&&calibration&&(cancel||fit)));
                bool destructive=label.IndexOf("clear",StringComparison.OrdinalIgnoreCase)>=0||
                    label.IndexOf("reset",StringComparison.OrdinalIgnoreCase)>=0||
                    method.Name=="RunDrivenGyroMount";
                bool invoke=destructive?ui.Confirm(label,"Perform "+label+" on the selected part?",allowed):ui.Button(label,allowed);
                if(invoke)
                {
                    ReleaseInput();
                    try{if(Live(m)&&e.active)e.Invoke();notice="";}
                    catch(Exception ex){notice=label+": "+ex.Message;Debug.LogWarning("[KST dashboard] "+ex);}
                }
            }
        }
    }
}

using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;

namespace KerbalStarTracker
{
    // The window is intentionally a native Unity IMGUI interface: no web
    // runtime, asset bundles, dependencies or network access.
    internal sealed class KSTDashboardUI : IDisposable
    {
        internal GUIStyle Window,Body,Heading,Muted,ButtonStyle,Selected,Stop,Input,Panel;
        private GUIStyle[] notices;
        private List<Texture2D> textures=new List<Texture2D>();
        private Texture2D pixel;
        private readonly Dictionary<string,string> drafts=new Dictionary<string,string>();
        private readonly Dictionary<string,string> originals=new Dictionary<string,string>();
        private const string FieldPrefix="KST_Dashboard_Number_";
        private string confirmation="";
        private float confirmTime;
        private int metric,navMetric=1,span=1;
        private readonly Color[] colors={new Color(.34f,.80f,1),new Color(1,.72f,.32f),new Color(.70f,.86f,.44f)};
        private static readonly CultureInfo IC=CultureInfo.InvariantCulture;
        private static readonly Color Ink=new Color(.88f,.93f,.98f),Dim=new Color(.64f,.72f,.80f);

        private Texture2D Solid(Color c)
        {
            var t=new Texture2D(1,1,TextureFormat.RGBA32,false);t.SetPixel(0,0,c);t.Apply();textures.Add(t);return t;
        }
        private GUIStyle Styled(GUIStyle source,Texture2D bg,Color text,int size)
        {
            var s=new GUIStyle(source);s.fontSize=size;
            s.normal.background=bg;s.normal.textColor=text;
            s.hover.background=bg;s.hover.textColor=text;
            s.active.background=bg;s.active.textColor=text;
            s.focused.background=bg;s.focused.textColor=text;
            s.onNormal.background=bg;s.onNormal.textColor=text;s.onHover.background=bg;s.onHover.textColor=text;
            s.onActive.background=bg;s.onActive.textColor=text;s.onFocused.background=bg;s.onFocused.textColor=text;
            return s;
        }
        internal KSTDashboardUI()
        {
            pixel=Solid(Color.white);
            Texture2D window=Solid(new Color(.065f,.095f,.145f,.98f)),
                panel=Solid(new Color(.11f,.155f,.22f)),
                button=Solid(new Color(.16f,.23f,.32f)),
                active=Solid(new Color(.11f,.38f,.55f)),
                red=Solid(new Color(.50f,.16f,.19f));
            Window=Styled(GUI.skin.window,window,Ink,16);Window.padding=new RectOffset(14,14,30,14);
            Window.border=new RectOffset(1,1,1,1);Window.alignment=TextAnchor.UpperCenter;
            Body=Styled(GUI.skin.label,null,Ink,14);Body.wordWrap=true;Body.richText=false;
            Heading=Styled(Body,null,new Color(.52f,.83f,1),16);Heading.fontStyle=FontStyle.Bold;
            Muted=Styled(Body,null,Dim,13);Muted.wordWrap=true;
            ButtonStyle=Styled(GUI.skin.button,button,Ink,14);ButtonStyle.wordWrap=true;
            ButtonStyle.border=new RectOffset(1,1,1,1);ButtonStyle.padding=new RectOffset(9,9,7,7);
            ButtonStyle.hover.background=active;ButtonStyle.active.background=active;
            Selected=Styled(ButtonStyle,active,Color.white,14);
            Stop=Styled(ButtonStyle,red,Color.white,14);Stop.fontStyle=FontStyle.Bold;
            Input=Styled(GUI.skin.textField,panel,Ink,14);Input.padding=new RectOffset(6,6,6,6);
            Input.border=new RectOffset(1,1,1,1);
            Panel=Styled(GUI.skin.box,panel,Ink,14);Panel.border=new RectOffset(1,1,1,1);Panel.padding=new RectOffset(8,8,7,7);
            notices=new GUIStyle[4];
            Color[] backgrounds={new Color(.12f,.20f,.30f),new Color(.35f,.25f,.09f),new Color(.10f,.29f,.23f),new Color(.46f,.15f,.20f)};
            for(int i=0;i<4;i++)
            {
                notices[i]=Styled(Body,Solid(backgrounds[i]),Ink,14);
                notices[i].padding=new RectOffset(10,10,8,8);notices[i].wordWrap=true;
            }
        }
        public void Dispose(){foreach(var t in textures)if(t!=null)UnityEngine.Object.Destroy(t);textures.Clear();}
        public void ResetDrafts(){drafts.Clear();originals.Clear();confirmation="";}
        public void CancelConfirmation(){confirmation="";}
        public bool EditingNumber{get{return (GUI.GetNameOfFocusedControl()??"").StartsWith(FieldPrefix,StringComparison.Ordinal);}}
        private static void GUIFocusClear(){GUI.FocusControl("");KSTFlightDashboard.ReleaseNumericInput();}
        internal void Section(string label){GUILayout.Space(9);GUILayout.Label(label,Heading);GUILayout.Space(2);}
        internal void Note(string s){GUILayout.Label(s,Muted);}
        internal void Alert(string s,int severity){GUILayout.Label(s??"--",notices[Mathf.Clamp(severity,0,3)],GUILayout.ExpandWidth(true));}
        internal void Check(string label,bool ok,string s){Alert((ok?"READY  ":"REQUIRED  ")+label+"  |  "+s,ok?2:1);}
        internal static int StatusSeverity(string text)
        {
            string s=(text??"").ToLowerInvariant();
            if(s.Contains("abort")||s.Contains("error:")||s.Contains("refused")||s.Contains("failed")||s.Contains("rejected")||s.Contains("invalid"))return 3;
            if(s.Contains("required")||s.Contains("waiting")||s.Contains("measure")||s.Contains("stale")||s.Contains("unavailable")||s.Contains("uncertain")||s.Contains("suspended"))return 1;
            if(s.Contains("verified")||s.Contains("complete")||s.Contains("calibrated")||s.Contains("goal_met"))return 2;
            return 0;
        }
        internal void Row(string name,string value,bool status=false)
        {
            GUILayout.BeginHorizontal(Panel);
            GUILayout.Label(name,Muted,GUILayout.Width(235));
            if(status)Alert(value,StatusSeverity(value));else GUILayout.Label(value??"--",Body,GUILayout.ExpandWidth(true));
            GUILayout.EndHorizontal();
        }
        internal bool Button(string label,bool enabled=true,bool critical=false)
        {
            bool was=GUI.enabled;GUI.enabled=was&&enabled;
            bool clicked=GUILayout.Button(label,critical?Stop:ButtonStyle,GUILayout.MinHeight(32),GUILayout.ExpandWidth(true));
            GUI.enabled=was;
            if(clicked)GUIFocusClear();
            return clicked;
        }
        internal bool Choice(string label,bool selected,bool enabled=true)
        {
            bool was=GUI.enabled;GUI.enabled=was&&enabled;
            bool clicked=GUILayout.Button(label,selected?Selected:ButtonStyle,GUILayout.MinHeight(32),GUILayout.ExpandWidth(true));GUI.enabled=was;
            if(clicked)GUIFocusClear();
            return clicked&&!selected;
        }
        internal bool Toggle(string label,bool value,bool editable)
        {
            GUILayout.BeginHorizontal(Panel);GUILayout.Label(label,Body,GUILayout.ExpandWidth(true));
            bool was=GUI.enabled;GUI.enabled=was&&editable;
            bool click=GUILayout.Button(value?"ON":"OFF",value?Selected:ButtonStyle,GUILayout.Width(86),GUILayout.Height(30));
            GUI.enabled=was;if(click)GUIFocusClear();
            GUILayout.EndHorizontal();return click;
        }
        internal bool Confirm(string label,string question,bool enabled)
        {
            if(confirmation==label&&Time.realtimeSinceStartup-confirmTime>15)confirmation="";
            if(!enabled&&confirmation==label)confirmation="";
            if(confirmation!=label)
            {
                if(Button(label,enabled)){confirmation=label;confirmTime=Time.realtimeSinceStartup;}
                return false;
            }
            Alert(question,1);GUILayout.BeginHorizontal();
            bool approved=Button("Confirm "+label,enabled,true);
            bool cancel=Button("Cancel",true);
            GUILayout.EndHorizontal();
            if(approved||cancel)confirmation="";
            return approved;
        }
        internal void Mode(string label,Func<string> readMode,bool editable,Action next)
        {
            // Drive the existing mode-cycle methods (including resets and
            // guards) rather than assigning the enable/compare-only flags.
            string current=readMode();
            GUILayout.BeginHorizontal(Panel);
            GUILayout.Label(label,Body,GUILayout.Width(235));
            foreach(string option in new[]{"OFF","SHADOW","ACTIVE"})
            {
                bool before=GUI.enabled;GUI.enabled=before&&editable;
                GUIStyle style=option==current?(option=="ACTIVE"?notices[2]:option=="SHADOW"?notices[1]:Selected):ButtonStyle;
                bool chosen=GUILayout.Button(option,style,GUILayout.MinHeight(31),GUILayout.ExpandWidth(true));
                GUI.enabled=before;
                if(chosen&&current!=option)
                {
                    GUIFocusClear();
                    for(int step=0;step<2&&readMode()!=option;step++)
                    {
                        string previous=readMode();next();if(readMode()==previous)break;
                    }
                }
            }
            GUILayout.EndHorizontal();
        }
        internal void Number(string label,float value,float min,float max,bool editable,Action<float> setter)
        {
            string actual=value.ToString("G9",IC);
            string old;
            if(!originals.TryGetValue(label,out old)||old!=actual)
            {drafts[label]=actual;originals[label]=actual;}
            GUILayout.BeginHorizontal(Panel);GUILayout.Label(label,Body,GUILayout.Width(235));
            bool was=GUI.enabled;GUI.enabled=was&&editable;
            GUI.SetNextControlName(FieldPrefix+label);
            string draft=GUILayout.TextField(drafts[label],24,Input,GUILayout.MinWidth(90),GUILayout.ExpandWidth(true));
            GUI.enabled=was;drafts[label]=draft;
            float result;
            bool valid=float.TryParse(draft,NumberStyles.Float,IC,out result)&&!float.IsNaN(result)&&!float.IsInfinity(result)&&result>=min&&result<=max;
            bool changed=draft!=actual;
            if(Button("Apply",editable&&valid&&changed)){setter(result);drafts[label]=result.ToString("G9",IC);originals[label]=drafts[label];}
            GUILayout.EndHorizontal();
            if(changed)Note(valid?"Current: "+actual+" — Apply to use new value.":"Enter a number in ["+min.ToString("G",IC)+", "+max.ToString("G",IC)+"] (decimal point). Current: "+actual);
        }
        internal void Progress(string label,double used,double cap)
        {
            Row(label,used.ToString("F3",IC)+" / "+cap.ToString("F3",IC));
            Rect rect=GUILayoutUtility.GetRect(10,10,GUILayout.ExpandWidth(true));
            Fill(rect,new Color(.20f,.26f,.34f));
            if(cap>0)Fill(new Rect(rect.x,rect.y,rect.width*Mathf.Clamp01((float)(used/cap)),rect.height),
                used>cap?new Color(.9f,.3f,.3f):new Color(.26f,.72f,.55f));
        }

        private void Fill(Rect r,Color col)
        {
            if(Event.current.type!=EventType.Repaint)return;
            Color old=GUI.color;GUI.color=col;GUI.DrawTexture(r,pixel);GUI.color=old;
        }
        private void Line(Vector2 a,Vector2 b,Color col,float width)
        {
            if(Event.current.type!=EventType.Repaint)return;
            Vector2 d=b-a;float length=d.magnitude;if(length<.01f)return;
            Matrix4x4 matrix=GUI.matrix;
            GUIUtility.RotateAroundPivot(Mathf.Atan2(d.y,d.x)*Mathf.Rad2Deg,a);
            Fill(new Rect(a.x,a.y-width*.5f,length,width),col);GUI.matrix=matrix;
        }
        private static bool Finite(double x){return !double.IsNaN(x)&&!double.IsInfinity(x);}
        private static double Value(KSTDashboardSample s,int metric,int channel)
        {
            switch(metric)
            {
                case 0:return s.Error;
                case 1:return channel==0?s.SampleSigma:channel==1?s.PredictedSigma:s.SigmaLimit;
                case 2:return channel==0?s.RateX:channel==1?s.RateY:s.RateZ;
                case 3:return channel==0?s.Pitch:channel==1?s.Yaw:s.Roll;
                case 4:return s.OpticalAge;
                case 5:return channel==0?s.Delivered:s.Remaining;
                case 6:return s.Cross;
                default:return s.Throttle;
            }
        }
        internal void DrawTelemetry(KSTDashboardHistory h,double now,bool busy,bool navOnly=false)
        {
            Section(navOnly?"Live MEKF telemetry":"Live controller telemetry");
            if(Toggle("Collect bounded telemetry history (5 Hz simulation time)",h.Recording,true))h.Recording=!h.Recording;
            if(Button("Clear telemetry history",true))h.Clear();
            Note(navOnly?"Published MEKF covariance and optical age, including uncertain estimates. No samples on stale gyro or warp.":
                "Only accepted control ticks are sampled. No samples during disarmed coast, warp or invalid navigation; traces are not ground truth. Recording does not require CSV logging.");
            string[] names={"Attitude error","Uncertainty","Gyro rate","Wheel commands","Optical age","Burn Δv","Transverse Δv","Throttle"};
            if(navOnly)
            {
                GUILayout.BeginHorizontal();
                if(Choice("MEKF uncertainty",navMetric==1,true))navMetric=1;
                if(Choice("Optical age",navMetric==4,true))navMetric=4;
                GUILayout.EndHorizontal();
            }
            else
            {
                for(int i=0;i<names.Length;i++)
                {
                    if(i%2==0)GUILayout.BeginHorizontal();
                    if(Choice(names[i],metric==i,true))metric=i;
                    if(i%2==1)GUILayout.EndHorizontal();
                }
            }
            int chosen=navOnly?navMetric:metric;
            GUILayout.BeginHorizontal();
            int[] seconds={15,60,120};
            for(int i=0;i<seconds.Length;i++)if(Choice(seconds[i]+" s",span==i,true))span=i;
            GUILayout.EndHorizontal();
            if(h.Count==0){Alert(navOnly?"No history yet. Enable recording and initialize MEKF.":"No history yet. Enable recording and run a calibration, hold or maneuver.",1);return;}
            var latest=h.At(h.Count-1);
            double age=now-latest.UT;
            bool live=h.Recording&&busy&&age>=0&&age<.6;
            Alert(live?"LIVE":"HISTORY — last accepted sample "+Math.Max(0,age).ToString("F1",IC)+" simulation seconds ago",live?2:0);
            string[][] legends={new[]{"Estimated attitude error"},new[]{"Sample 3σ","Selected predicted 3σ","Controller limit"},
                new[]{"Gyro X","Gyro Y","Gyro Z"},new[]{"Pitch","Yaw","Roll"},new[]{"Optical age"},
                new[]{"Delivered forward","Remaining vector norm"},new[]{"Transverse residual"},new[]{"Throttle command"}};
            string[] units={"arcsec","arcsec","deg/s","normalized","s","m/s","m/s","fraction"};
            string[] labels=legends[chosen];
            if(navOnly&&chosen==1)labels=new[]{"Guarded MEKF 3σ","Predicted (not available)","MEKF validity limit"};
            double end=latest.UT,begin=end-seconds[span],min=0,max=0;
            int first=0;
            while(first<h.Count&&h.At(first).UT<begin)first++;
            for(int i=first;i<h.Count;i++)
                for(int j=0;j<labels.Length;j++)
                {
                    double v=Value(h.At(i),chosen,j);
                    if(Finite(v)){min=Math.Min(min,v);max=Math.Max(max,v);}
                }
            if(chosen==3){min=Math.Min(min,-.01);max=Math.Max(max,.01);}
            if(chosen==7){min=0;max=1;}
            if(max-min<1e-8)max=min+1;
            Rect whole=GUILayoutUtility.GetRect(200,246,GUILayout.ExpandWidth(true));
            Rect graph=new Rect(whole.x+66,whole.y+12,Mathf.Max(20,whole.width-81),whole.height-38);
            Fill(whole,new Color(.045f,.071f,.11f));
            for(int i=0;i<=4;i++)
            {
                float y=graph.y+graph.height*i/4;
                Line(new Vector2(graph.x,y),new Vector2(graph.xMax,y),new Color(.23f,.30f,.39f),1);
                GUI.Label(new Rect(whole.x+3,y-9,62,20),(max-(max-min)*i/4).ToString("G3",IC),Muted);
                float x=graph.x+graph.width*i/4;
                Line(new Vector2(x,graph.y),new Vector2(x,graph.yMax),new Color(.23f,.30f,.39f),1);
                GUI.Label(new Rect(x-18,graph.yMax+2,50,20),(-seconds[span]+seconds[span]*i/4.0).ToString("G",IC),Muted);
            }
            // Each segment must be adjacent in simulation time. A reset clears
            // history; a coast gap is not bridged by an invented line.
            for(int j=0;j<labels.Length;j++)
            {
                for(int i=first+1;i<h.Count;i++)
                {
                    var a=h.At(i-1);var b=h.At(i);double va=Value(a,chosen,j),vb=Value(b,chosen,j);
                    if(!Finite(va)||!Finite(vb)||b.UT-a.UT>.6)continue;
                    Vector2 pa=new Vector2(graph.x+(float)((a.UT-begin)/seconds[span])*graph.width,graph.yMax-(float)((va-min)/(max-min))*graph.height);
                    Vector2 pb=new Vector2(graph.x+(float)((b.UT-begin)/seconds[span])*graph.width,graph.yMax-(float)((vb-min)/(max-min))*graph.height);
                    Line(pa,pb,colors[j],1.6f);
                }
                if(navOnly&&chosen==1&&j==1)continue;
                double last=Value(latest,chosen,j);
                GUILayout.BeginHorizontal();Rect chip=GUILayoutUtility.GetRect(13,13,GUILayout.Width(13),GUILayout.Height(13));
                Fill(chip,colors[j]);GUILayout.Label(labels[j],Body);GUILayout.FlexibleSpace();
                GUILayout.Label(Finite(last)?last.ToString("G5",IC)+" "+units[chosen]:"--",Body);GUILayout.EndHorizontal();
            }
            Note("Time axis: seconds relative to last recorded sample. Vertical axis: "+units[chosen]+".");
        }
    }
}

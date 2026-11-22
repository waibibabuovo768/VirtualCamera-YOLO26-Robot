using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using System.Windows.Forms;
using ABB.Robotics.Math;
using ABB.Robotics.RobotStudio;
using ABB.Robotics.RobotStudio.Environment;
using ABB.Robotics.RobotStudio.Stations;
using ABB.Robotics.RobotStudio.Stations.Forms;

namespace IndependentViewProbe
{
    public static class AddInMain
    {
        private static ProbeRun _activeRun;

        // Entry point expected by a legacy General Add-In manifest.
        public static void AddinMain()
        {
            _activeRun = new ProbeRun();
            _activeRun.Start();
        }
    }

    internal sealed class ProbeRun
    {
        private static readonly string ExpectedHostPath =
            Environment.GetEnvironmentVariable("ROBOTSTUDIO_BIN64_EXE")
            ?? @"D:\robot\Bin64\RobotStudio.exe";
        private const string ExpectedHostVersion = "6.8.8148.134";
        private const string WindowCaption = "Independent View Probe 20261108";

        private readonly string _runId;
        private readonly ProbeLogger _log;
        private readonly string _projectRoot;
        private Station _station;
        private GraphicControl _graphicControl;
        private Camera _v1Camera;
        private DocumentWindow _documentWindow;
        private bool _initialized;
        private bool _captureQueued;
        private bool _undoStepActive;
        private readonly object _lifecycleSync = new object();
        private readonly Queue<LifecycleSignal> _lifecycleSignals = new Queue<LifecycleSignal>();
        private readonly Dictionary<Station, StationContext> _stationContexts =
            new Dictionary<Station, StationContext>(StationReferenceComparer.Instance);
        private StationContext _activeStationContext;
        private bool _lifecycleSubscribed;
        private bool _idleSubscribed;
        private bool _exitingSubscribed;
        private bool _shuttingDown;
        private int _entryThreadId;
        private int _uiIdleThreadId;
        private SmartComponent _triggerComponent;
        private IOSignal _triggerSignal;
        private IOSignalChangedEventHandler _triggerValueChangedHandler;
        private int _lastTriggerValue;
        private bool _triggerSubscriptionActive;
        // 截图完成后自动触发一次 YOLO 推理（一次截图 -> 一次子进程 -> 一次推理 -> 一次 JSON）。
        private string _lastInferenceFrameId;
        private readonly object _inferenceSync = new object();
        private static readonly string InferencePython =
            Environment.GetEnvironmentVariable("YOLO_PYTHON")
            ?? @"C:\Users\Administrator\miniconda3\envs\yolo26\python.exe";
        private static readonly string InferenceScript =
            Environment.GetEnvironmentVariable("YOLO_INFER_SCRIPT")
            ?? @"E:\yolo26\scripts\infer_one.py";
        // 截图纯数字递增编号：1.png / 2.png / 3.png ...。重启后扫描目录最大编号继续递增。
        private int _nextFrameNumber = -1;
        private readonly object _frameNumberSync = new object();

        private enum StationLifecycleState
        {
            Waiting,
            Initializing,
            Initialized,
            Cleaning,
            Closed
        }

        private sealed class StationContext
        {
            public Station Station;
            public StationLifecycleState State;
            public bool IsActive;
            public bool GraphicInitialized;
            public GraphicControl GraphicControl;
            public DocumentWindow DocumentWindow;
            public EventHandler ClosedHandler;
        }

        private sealed class LifecycleSignal
        {
            public string Name;
            public int CallbackThreadId;
            public string SenderType;
            public Station ClosedStation;
        }

        private sealed class StationReferenceComparer : IEqualityComparer<Station>
        {
            public static readonly StationReferenceComparer Instance = new StationReferenceComparer();

            public bool Equals(Station left, Station right)
            {
                return Object.ReferenceEquals(left, right);
            }

            public int GetHashCode(Station station)
            {
                return station == null ? 0 : RuntimeHelpers.GetHashCode(station);
            }
        }

        public ProbeRun()
        {
            _runId = DateTime.Now.ToString("yyyyMMdd_HHmmss_fff");
            string assemblyDirectory = Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location);
            _projectRoot = Path.GetFullPath(Path.Combine(assemblyDirectory, ".."));
            Directory.CreateDirectory(Path.Combine(_projectRoot, "logs"));
            Directory.CreateDirectory(Path.Combine(_projectRoot, "screenshots"));
            Directory.CreateDirectory(Path.Combine(_projectRoot, "results"));
            _log = new ProbeLogger(Path.Combine(_projectRoot, "logs", "IndependentViewProbe_" + _runId + ".log"));
        }

        public void Start()
        {
            _entryThreadId = Thread.CurrentThread.ManagedThreadId;
            _log.Write("EXPERIMENT_START", "RunId=" + _runId);
            _log.Write("ENTRY_THREAD", "ManagedThreadId=" + _entryThreadId
                + "|SynchronizationContext=" + (SynchronizationContext.Current == null
                    ? "<null>" : SynchronizationContext.Current.GetType().FullName));
            try
            {
                LogHost();
                RuntimeDependencyGate.CheckAndLog(_log);
                SubscribeLifecycleEvents();
                QueueLifecycleSignal("STARTUP_ACTIVE_STATION_CHECK", null, null);
            }
            catch (Exception exception)
            {
                _log.WriteException("ADDIN_FATAL", exception);
            }
        }

        private void SubscribeLifecycleEvents()
        {
            try
            {
                Project.ProjectAdded += OnProjectAdded;
                Project.ActiveProjectChanged += OnActiveProjectChanged;
                Project.ProjectRemoved += OnProjectRemoved;
                _lifecycleSubscribed = true;
                _log.Write("LIFECYCLE_SUBSCRIBED", "ProjectAdded|ActiveProjectChanged|ProjectRemoved");
            }
            catch (Exception exception)
            {
                _log.WriteException("LIFECYCLE_SUBSCRIBE_EXCEPTION", exception);
            }

            try
            {
                UIEnvironment.Idle += OnUiIdle;
                _idleSubscribed = true;
                _log.Write("UI_IDLE_DISPATCH_SUBSCRIBED", "UIEnvironment.Idle; event-driven queue drain, no Station polling.");
            }
            catch (Exception exception)
            {
                _log.WriteException("UI_IDLE_SUBSCRIBE_EXCEPTION", exception);
            }

            try
            {
                UIEnvironment.Exited += OnApplicationExited;
                _exitingSubscribed = true;
                _log.Write("APPLICATION_EXIT_SUBSCRIBED", "UIEnvironment.Exited");
            }
            catch (Exception exception)
            {
                _log.WriteException("APPLICATION_EXIT_SUBSCRIBE_EXCEPTION", exception);
            }
        }

        private void OnProjectAdded(object sender, EventArgs e)
        {
            QueueLifecycleSignal("ProjectAdded", sender, null);
        }

        private void OnActiveProjectChanged(object sender, EventArgs e)
        {
            QueueLifecycleSignal("ActiveProjectChanged", sender, null);
        }

        private void OnProjectRemoved(object sender, EventArgs e)
        {
            QueueLifecycleSignal("ProjectRemoved", sender, sender as Station);
        }

        private void QueueLifecycleSignal(string name, object sender, Station closedStation)
        {
            LifecycleSignal signal = new LifecycleSignal
            {
                Name = name,
                CallbackThreadId = Thread.CurrentThread.ManagedThreadId,
                SenderType = sender == null ? "<null>" : sender.GetType().FullName,
                ClosedStation = closedStation
            };
            lock (_lifecycleSync)
            {
                _lifecycleSignals.Enqueue(signal);
            }
        }

        private void OnUiIdle(object sender, EventArgs e)
        {
            int threadId = Thread.CurrentThread.ManagedThreadId;
            if (_uiIdleThreadId == 0)
            {
                _uiIdleThreadId = threadId;
                _log.Write("UI_IDLE_THREAD", "ManagedThreadId=" + threadId
                    + "|Role=public UIEnvironment.Idle event dispatch thread");
            }

            List<LifecycleSignal> signals = new List<LifecycleSignal>();
            lock (_lifecycleSync)
            {
                while (_lifecycleSignals.Count > 0)
                    signals.Add(_lifecycleSignals.Dequeue());
            }
            if (signals.Count == 0 || _shuttingDown)
                return;

            try
            {
                foreach (LifecycleSignal signal in signals)
                {
                    _log.Write("LIFECYCLE_EVENT", "Name=" + signal.Name
                        + "|CallbackThreadId=" + signal.CallbackThreadId
                        + "|DispatchThreadId=" + threadId
                        + "|SenderType=" + signal.SenderType);
                    if (signal.ClosedStation != null)
                    {
                        StationContext closedContext;
                        if (_stationContexts.TryGetValue(signal.ClosedStation, out closedContext))
                            CleanupStationContext(closedContext, "ProjectRemoved");
                        else
                            _log.Write("DUPLICATE_CLOSE_SIGNAL_IGNORED", "No live context for Station identity "
                                + RuntimeHelpers.GetHashCode(signal.ClosedStation));
                    }
                }

                CleanupClosedStations(signals);
                SynchronizeActiveStation(signals);
            }
            catch (Exception exception)
            {
                _log.WriteException("LIFECYCLE_DISPATCH_EXCEPTION", exception);
            }
        }

        private void CleanupClosedStations(IList<LifecycleSignal> signals)
        {
            bool checkClosedProjects = signals.Any(s => s.Name == "ProjectRemoved" || s.Name == "StationClosed");
            if (!checkClosedProjects)
                return;

            Project[] openProjects = Project.OpenProjects == null
                ? new Project[0] : Project.OpenProjects.ToArray();
            foreach (StationContext context in _stationContexts.Values.ToArray())
            {
                if (context.State == StationLifecycleState.Closed)
                    continue;
                bool remainsOpen = openProjects.Any(project => Object.ReferenceEquals(project, context.Station));
                bool explicitlyClosed = signals.Any(signal => Object.ReferenceEquals(signal.ClosedStation, context.Station));
                if (!remainsOpen || explicitlyClosed)
                    CleanupStationContext(context, explicitlyClosed ? "StationClosed" : "ProjectRemoved");
            }
        }

        private void SynchronizeActiveStation(IList<LifecycleSignal> signals)
        {
            Station activeStation = Station.ActiveStation;
            _log.Write("ACTIVE_STATION_CHECK", "TriggeredBy=" + String.Join(",", signals.Select(s => s.Name).Distinct().ToArray())
                + "|IsNull=" + (activeStation == null)
                + "|Name=" + (activeStation == null ? "<none>" : activeStation.Name)
                + "|DispatchThreadId=" + Thread.CurrentThread.ManagedThreadId);

            if (activeStation == null)
            {
                if (_activeStationContext != null)
                    DeactivateStationContext(_activeStationContext, "ActiveStation became null");
                _station = null;
                _graphicControl = null;
                _documentWindow = null;
                _initialized = false;
                _log.Write("WAITING_FOR_STATION", "Lifecycle subscriptions remain active; ProbeRun is not terminated.");
                return;
            }

            StationContext context = GetOrCreateStationContext(activeStation);
            if (_activeStationContext != null && !Object.ReferenceEquals(_activeStationContext, context))
                DeactivateStationContext(_activeStationContext, "ActiveProjectChanged");

            _activeStationContext = context;
            context.IsActive = true;
            _station = context.Station;
            _graphicControl = context.GraphicControl;
            _documentWindow = context.DocumentWindow;
            _initialized = context.GraphicInitialized;

            if (context.State == StationLifecycleState.Closed)
            {
                _log.Write("CLOSED_STATION_REACTIVATION_IGNORED", "Closed context should have been removed before activation.");
                return;
            }

            if (context.State == StationLifecycleState.Initialized)
            {
                if (context.DocumentWindow != null)
                    context.DocumentWindow.Visible = true;
                _log.Write("STATION_CONTEXT_REUSED", "Station identity already initialized; existing view reused without duplicate creation.");
                return;
            }

            if (context.State == StationLifecycleState.Initializing || context.State == StationLifecycleState.Cleaning)
            {
                _log.Write("STATION_INITIALIZATION_SKIPPED", "State=" + context.State);
                return;
            }

            InitializeStationContext(context);
        }

        private StationContext GetOrCreateStationContext(Station station)
        {
            StationContext context;
            if (_stationContexts.TryGetValue(station, out context))
                return context;

            context = new StationContext { Station = station, State = StationLifecycleState.Waiting };
            context.ClosedHandler = delegate(object sender, EventArgs args)
            {
                QueueLifecycleSignal("StationClosed", sender, station);
            };
            station.Closed += context.ClosedHandler;
            _stationContexts.Add(station, context);
            _log.Write("STATION_CONTEXT_CREATED", "Name=" + station.Name
                + "|IdentityHash=" + RuntimeHelpers.GetHashCode(station)
                + "|EventCallbackThreadId=" + Thread.CurrentThread.ManagedThreadId);
            return context;
        }

        private void InitializeStationContext(StationContext context)
        {
            context.State = StationLifecycleState.Initializing;
            _station = context.Station;
            _graphicControl = null;
            _documentWindow = null;
            _initialized = false;
            _log.Write("STATION_INITIALIZATION_THREAD", "ManagedThreadId=" + Thread.CurrentThread.ManagedThreadId
                + "|EntryThreadId=" + _entryThreadId + "|UiIdleThreadId=" + _uiIdleThreadId);
            _log.Write("STATION_INITIALIZING", "Name=" + context.Station.Name
                + "|IdentityHash=" + RuntimeHelpers.GetHashCode(context.Station));

            try
            {
                if (!RuntimeDependencyGate.CheckAndLog(_log))
                    throw new InvalidOperationException("Bin64 runtime dependency gate failed; view creation was blocked.");
                LogProjectDirty("BEFORE_VIEW_SETUP");
                CreateAndRegisterView(context.Station);
                context.GraphicControl = _graphicControl;
                context.DocumentWindow = _documentWindow;
                context.GraphicInitialized = _initialized;
                context.State = StationLifecycleState.Initialized;
                _log.Write("STATION_INITIALIZED", "Name=" + context.Station.Name
                    + "|IdentityHash=" + RuntimeHelpers.GetHashCode(context.Station)
                    + "|GraphicInitialized=" + context.GraphicInitialized
                    + "|ThreadId=" + Thread.CurrentThread.ManagedThreadId);
                BindTriggerSignal(context.Station);
            }
            catch (Exception exception)
            {
                _log.WriteException("STATION_INITIALIZATION_FAILED", exception);
                CleanupViewResources(context, "Initialization failure");
                context.State = StationLifecycleState.Waiting;
                context.GraphicInitialized = false;
                if (Object.ReferenceEquals(_activeStationContext, context))
                {
                    _graphicControl = null;
                    _documentWindow = null;
                    _initialized = false;
                }
                _log.Write("STATION_WAITING_AFTER_FAILURE", "A later Project lifecycle event may retry this Station.");
            }
        }

        private void DeactivateStationContext(StationContext context, string reason)
        {
            if (context == null || context.State == StationLifecycleState.Closed || context.State == StationLifecycleState.Cleaning)
                return;
            context.IsActive = false;
            if (context.DocumentWindow != null)
            {
                try { context.DocumentWindow.Visible = false; }
                catch (Exception exception) { _log.WriteException("STATION_WINDOW_HIDE_EXCEPTION", exception); }
            }
            _log.Write("STATION_DEACTIVATED", "Name=" + context.Station.Name
                + "|IdentityHash=" + RuntimeHelpers.GetHashCode(context.Station)
                + "|Reason=" + reason
                + "|ResourcesRetainedUntilStationClose=true");
        }

        private void CleanupStationContext(StationContext context, string reason)
        {
            if (context == null || context.State == StationLifecycleState.Cleaning || context.State == StationLifecycleState.Closed)
                return;
            context.State = StationLifecycleState.Cleaning;
            context.IsActive = false;
            _log.Write("STATION_CLEANING", "Name=" + context.Station.Name
                + "|IdentityHash=" + RuntimeHelpers.GetHashCode(context.Station)
                + "|Reason=" + reason
                + "|ThreadId=" + Thread.CurrentThread.ManagedThreadId);
            if (context.ClosedHandler != null)
            {
                try { context.Station.Closed -= context.ClosedHandler; }
                catch (Exception exception) { _log.WriteException("STATION_CLOSED_UNSUBSCRIBE_EXCEPTION", exception); }
                context.ClosedHandler = null;
            }
            if (Object.ReferenceEquals(_station, context.Station) || _station == null)
                UnbindTriggerSignal();
            CleanupViewResources(context, reason);
            context.State = StationLifecycleState.Closed;
            if (Object.ReferenceEquals(_activeStationContext, context))
            {
                _activeStationContext = null;
                _station = null;
                _graphicControl = null;
                _documentWindow = null;
                _initialized = false;
            }
            _stationContexts.Remove(context.Station);
            _log.Write("STATION_CLOSED", "Name=" + context.Station.Name
                + "|IdentityHash=" + RuntimeHelpers.GetHashCode(context.Station));
        }

        private void CleanupViewResources(StationContext context, string reason)
        {
            bool isActiveContext = Object.ReferenceEquals(_activeStationContext, context);
            DocumentWindow window = context.DocumentWindow ?? (isActiveContext ? _documentWindow : null);
            GraphicControl control = context.GraphicControl ?? (isActiveContext ? _graphicControl : null);
            if (window != null)
            {
                try
                {
                    if (UIEnvironment.Windows.Contains(window))
                        UIEnvironment.Windows.Remove(window);
                    window.Close();
                    window.Dispose();
                    _log.Write("DOCUMENT_WINDOW_CLEANED", "Reason=" + reason);
                }
                catch (Exception exception) { _log.WriteException("DOCUMENT_WINDOW_CLEANUP_EXCEPTION", exception); }
            }
            if (control != null)
            {
                try
                {
                    control.Dispose();
                    _log.Write("GRAPHIC_CONTROL_CLEANED", "Reason=" + reason);
                }
                catch (Exception exception) { _log.WriteException("GRAPHIC_CONTROL_CLEANUP_EXCEPTION", exception); }
            }
            context.DocumentWindow = null;
            context.GraphicControl = null;
        }

        private void OnApplicationExited(object sender, EventArgs e)
        {
            int threadId = Thread.CurrentThread.ManagedThreadId;
            _log.Write("APPLICATION_EXITED_EVENT", "CallbackThreadId=" + threadId + "|UiIdleThreadId=" + _uiIdleThreadId);
            if (_uiIdleThreadId != 0 && threadId == _uiIdleThreadId)
            {
                foreach (StationContext context in _stationContexts.Values.ToArray())
                    CleanupStationContext(context, "Application exiting");
            }
            else
            {
                _log.Write("APPLICATION_EXIT_CLEANUP_SKIPPED", "Exiting callback thread was not confirmed as UIEnvironment.Idle dispatch thread.");
            }
            UnsubscribeGlobalEvents();
        }

        private void UnsubscribeGlobalEvents()
        {
            if (_lifecycleSubscribed)
            {
                Project.ProjectAdded -= OnProjectAdded;
                Project.ActiveProjectChanged -= OnActiveProjectChanged;
                Project.ProjectRemoved -= OnProjectRemoved;
                _lifecycleSubscribed = false;
            }
            if (_idleSubscribed)
            {
                UIEnvironment.Idle -= OnUiIdle;
                _idleSubscribed = false;
            }
            if (_exitingSubscribed)
            {
                UIEnvironment.Exited -= OnApplicationExited;
                _exitingSubscribed = false;
            }
            UnbindTriggerSignal();
            _shuttingDown = true;
            _log.Write("GLOBAL_EVENTS_UNSUBSCRIBED", "RobotStudio application exit path.");
        }

        private void LogHost()
        {
            Process process = Process.GetCurrentProcess();
            string executablePath = process.MainModule == null ? "<unavailable>" : process.MainModule.FileName;
            string fileVersion = "<unavailable>";
            if (!String.Equals(executablePath, "<unavailable>", StringComparison.Ordinal))
                fileVersion = FileVersionInfo.GetVersionInfo(executablePath).FileVersion;

            _log.Write("HOST", "ProcessName=" + process.ProcessName
                + "|PID=" + process.Id
                + "|Is64BitProcess=" + System.Environment.Is64BitProcess
                + "|Executable=" + executablePath
                + "|FileVersion=" + fileVersion
                + "|ExpectedExecutable=" + ExpectedHostPath
                + "|ExpectedVersion=" + ExpectedHostVersion);
        }

        private void CreateAndRegisterView(Station station)
        {
            try
            {
                Project.UndoContext.BeginUndoStep("IndependentViewProbe_CreateView");
                _undoStepActive = true;
                _log.Write("UNDO_BEGIN", "IndependentViewProbe_CreateView");

                _graphicControl = new GraphicControl();
                _graphicControl.Initialized += OnGraphicInitialized;
                _graphicControl.RootObject = station;
                _graphicControl.HandleCreated += OnGraphicHandleCreated;
                _graphicControl.SizeChanged += OnGraphicSizeChanged;
                _log.Write("GRAPHIC_CONTROL_CREATED_AND_INITIALIZED_SUBSCRIBED", "Initialized handler attached immediately after construction, before RootObject assignment.");
                _log.Write("ROOT_OBJECT_SET", "RootObject=" + _graphicControl.RootObject.GetType().FullName
                    + "|StationName=" + station.Name);

                _v1Camera = new Camera();
                _graphicControl.Camera = _v1Camera;
                ApplyV1Camera(_v1Camera, "view-created");
                Camera camera = _v1Camera;
                _log.Write("CAMERA_BOUND", "V1 Camera assigned to the second GraphicControl; camera was not added to Station.Cameras.");

                string windowId = "IndependentViewProbe." + Guid.NewGuid().ToString("N");
                _documentWindow = new DocumentWindow(windowId, _graphicControl, WindowCaption);
                _documentWindow.VisibleChanged += OnWindowVisibleChanged;
                _log.Write("DOCUMENT_WINDOW_CREATED", "Id=" + windowId + "|Caption=" + WindowCaption);

                UIEnvironment.Windows.Add(_documentWindow);
                bool registered = UIEnvironment.Windows.Contains(_documentWindow);
                _log.Write("WINDOWS_ADD", "Add returned without exception|CollectionContainsWindow=" + registered);
                LogControlState("AFTER_WINDOWS_ADD");
                LogWindowState("AFTER_WINDOWS_ADD");

                if (!registered)
                    throw new InvalidOperationException("UIEnvironment.Windows.Add returned, but the window was not found in the collection.");

                // Synchronize this independent control (never ActiveGraphicControl)
                // after it has been registered, then request a redraw.
                _graphicControl.SyncCamera(camera, true, 0f);
                _graphicControl.Update();
                _log.Write("CAMERA_SYNCED_AND_VIEW_UPDATED", "Target=second GraphicControl|SyncCamera(updateView=true,time=0)|Update() called|CameraLookFrom="
                    + camera.LookFrom.ToString(6, ",")
                    + "|CameraLookAt=" + camera.LookAt.ToString(6, ",")
                    + "|CameraUpDirection=" + camera.UpDirection.ToString(6, ","));

            }
            catch (Exception exception)
            {
                _log.WriteException("VIEW_CREATION_EXCEPTION", exception);
                if (_undoStepActive)
                {
                    try
                    {
                        Project.UndoContext.CancelUndoStep(CancelUndoStepType.Rollback);
                        _log.Write("UNDO_ROLLBACK", "CancelUndoStep(Rollback) completed.");
                    }
                    catch (Exception rollbackException)
                    {
                        _log.WriteException("UNDO_ROLLBACK_EXCEPTION", rollbackException);
                    }
                }
                throw;
            }
            finally
            {
                if (_undoStepActive)
                {
                    try
                    {
                        Project.UndoContext.EndUndoStep();
                        _log.Write("UNDO_END", "EndUndoStep completed.");
                    }
                    catch (Exception endException)
                    {
                        _log.WriteException("UNDO_END_EXCEPTION", endException);
                    }
                    finally
                    {
                        _undoStepActive = false;
                    }
                }
            }

            LogProjectDirty("AFTER_VIEW_SETUP");
            _log.Write("VIEW_SETUP_COMPLETE", "UndoStep ended. Automatic screenshot disabled; capture is now driven exclusively by the cameratrigger.trigger 0->1 rising edge.");
        }

        private void OnGraphicInitialized(object sender, EventArgs e)
        {
            if (!Object.ReferenceEquals(sender, _graphicControl))
            {
                _log.Write("STALE_GRAPHIC_INITIALIZED_IGNORED", "Sender did not match the active GraphicControl.");
                return;
            }
            _initialized = true;
            if (_activeStationContext != null)
                _activeStationContext.GraphicInitialized = true;
            _log.Write("GRAPHIC_INITIALIZED", "GraphicControl.Initialized fired; this is control initialization evidence, not proof of a rendered scene.");
            LogControlState("ON_INITIALIZED");
        }

        private void OnGraphicHandleCreated(object sender, EventArgs e)
        {
            if (!Object.ReferenceEquals(sender, _graphicControl))
            {
                _log.Write("STALE_HANDLE_CREATED_IGNORED", "Sender did not match the active GraphicControl.");
                return;
            }
            _log.Write("WINFORMS_HANDLE_CREATED", "HandleCreated event fired.");
            LogControlState("ON_HANDLE_CREATED");
        }

        private void OnGraphicSizeChanged(object sender, EventArgs e)
        {
            if (!Object.ReferenceEquals(sender, _graphicControl))
            {
                _log.Write("STALE_SIZE_CHANGED_IGNORED", "Sender did not match the active GraphicControl.");
                return;
            }
            LogControlState("ON_SIZE_CHANGED");
        }

        private void OnWindowVisibleChanged(object sender, EventArgs e)
        {
            if (!Object.ReferenceEquals(sender, _documentWindow))
            {
                _log.Write("STALE_WINDOW_VISIBLE_CHANGED_IGNORED", "Sender did not match the active DocumentWindow.");
                return;
            }
            _log.Write("DOCUMENT_WINDOW_VISIBLE_CHANGED", "VisibleChanged event fired.");
            LogWindowState("ON_VISIBLE_CHANGED");
            if (_documentWindow.IsVisible && _graphicControl != null)
            {
                Camera camera = _graphicControl.Camera ?? _v1Camera;
                if (camera != null)
                {
                    if (!Object.ReferenceEquals(_graphicControl.Camera, camera))
                        _graphicControl.Camera = camera;
                    ApplyV1Camera(camera, "window-visible");
                }
                else
                    _log.Write("V1_CAMERA_RESTORE_SKIPPED", "No existing V1 camera is available to rebind; no duplicate Camera was created.");
            }
        }

        private void ApplyV1Camera(Camera camera, string reason)
        {
            if (camera == null)
                throw new ArgumentNullException("camera");

            Vector3 lookFrom = new Vector3(0.621659912109375, 1.14375244140625, 7.5062080078125);
            Vector3 lookAt = new Vector3(0.620924194335937, 0.857377624511719, 0.108652366638184);
            Vector3 upDirection = new Vector3(0, 0, 1);
            camera.SetView(lookAt, lookFrom, upDirection);
            camera.Projection = GraphicProjection.Perspective;
            camera.FieldOfView = 30;

            _v1Camera = camera;
            if (_graphicControl != null)
            {
                if (!Object.ReferenceEquals(_graphicControl.Camera, camera))
                    _graphicControl.Camera = camera;
                _graphicControl.SyncCamera(camera, true, 0f);
                _graphicControl.Update();
            }

            _log.Write("V1_CAMERA_APPLIED", "Reason=" + reason
                + "|LookFrom=" + camera.LookFrom.ToString(7, ",")
                + "|LookAt=" + camera.LookAt.ToString(7, ",")
                + "|UpDirection=" + camera.UpDirection.ToString(7, ",")
                + "|Projection=" + camera.Projection
                + "|FieldOfView=" + camera.FieldOfView);
        }

        private void TryQueueScreenshot(string source)
        {
            // Automatic capture is no longer triggered; this is only invoked on demand (signal rising edge).
            _log.Write("SCREENSHOT_REQUESTED", "Source=" + source
                + "|CaptureQueued=" + _captureQueued
                + "|Initialized=" + _initialized
                + "|GraphicControlNull=" + (_graphicControl == null)
                + "|DocumentWindowNull=" + (_documentWindow == null)
                + "|HandleCreated=" + (_graphicControl == null ? "<n/a>" : _graphicControl.IsHandleCreated.ToString()));

            if (_captureQueued)
            {
                _log.Write("SCREENSHOT_REJECTED", "Reason=CaptureAlreadyQueued|Source=" + source);
                return;
            }
            if (!_initialized)
            {
                _log.Write("SCREENSHOT_REJECTED", "Reason=NotInitialized|Source=" + source);
                return;
            }
            if (_graphicControl == null)
            {
                _log.Write("SCREENSHOT_REJECTED", "Reason=GraphicControlNull|Source=" + source);
                return;
            }
            if (_documentWindow == null)
            {
                _log.Write("SCREENSHOT_REJECTED", "Reason=DocumentWindowNull|Source=" + source);
                return;
            }
            if (!_graphicControl.IsHandleCreated)
            {
                _log.Write("SCREENSHOT_REJECTED", "Reason=HandleNotCreated|Source=" + source);
                return;
            }

            _captureQueued = true;
            try
            {
                _log.Write("SCREENSHOT_QUEUED", "Source=" + source
                    + "|Initialized=true|HandleCreated=true|IsVisible=" + _documentWindow.IsVisible
                    + "|ActiveTab=" + _documentWindow.ActiveTab);
                CaptureScreenshotNow();
            }
            catch (Exception exception)
            {
                _log.WriteException("SCREENSHOT_QUEUE_EXCEPTION", exception);
            }
            finally
            {
                _captureQueued = false;
            }
        }

        // Finds and binds the cameratrigger.trigger digital input signal on the given station.
        // Subscribes to IOSignalValueChanged for 0->1 rising-edge detection only.
        private void BindTriggerSignal(Station station)
        {
            UnbindTriggerSignal();

            if (station == null)
            {
                _log.Write("TRIGGER_BIND_SKIPPED", "Station is null; no signal subscription.");
                return;
            }

            SmartComponent triggerComponent = null;
            IOSignal triggerSignal = null;
            try
            {
                foreach (object o in station.GraphicComponents)
                {
                    Type t = o.GetType();
                    if (!typeof(SmartComponent).IsAssignableFrom(t))
                        continue;
                    PropertyInfo nameProp = t.GetProperty("Name");
                    string name = nameProp == null ? "" : (nameProp.GetValue(o, null) == null ? "" : nameProp.GetValue(o, null).ToString());
                    if (name != "cameratrigger")
                        continue;

                    triggerComponent = (SmartComponent)o;
                    foreach (object s in triggerComponent.IOSignals)
                    {
                        Type st = s.GetType();
                        PropertyInfo sn = st.GetProperty("Name");
                        string sname = sn == null ? "" : (sn.GetValue(s, null) == null ? "" : sn.GetValue(s, null).ToString());
                        if (sname == "trigger")
                        {
                            triggerSignal = (IOSignal)s;
                            break;
                        }
                    }
                    if (triggerSignal != null)
                        break;
                }
            }
            catch (Exception exception)
            {
                _log.WriteException("TRIGGER_SIGNAL_LOOKUP_EXCEPTION", exception);
            }

            if (triggerComponent == null || triggerSignal == null)
            {
                _log.Write("TRIGGER_SIGNAL_NOT_FOUND", "cameratrigger.trigger not found in station " + station.Name + "; no capture subscription.");
                return;
            }

            _triggerComponent = triggerComponent;
            _triggerSignal = triggerSignal;

            // Record the current value so a signal already sitting at 1 does not fire a spurious rising edge on subscription.
            try
            {
                object v = _triggerSignal.GetType().GetProperty("Value").GetValue(_triggerSignal, null);
                _lastTriggerValue = v == null ? 0 : Convert.ToInt32(v);
            }
            catch (Exception exception)
            {
                _lastTriggerValue = 0;
                _log.WriteException("TRIGGER_INITIAL_VALUE_READ_EXCEPTION", exception);
            }

            _triggerValueChangedHandler = delegate(object sender, IOSignalChangedEventArgs e)
            {
                OnTriggerValueChanged(e);
            };

            try
            {
                _triggerComponent.IOSignalValueChanged += _triggerValueChangedHandler;
                _triggerSubscriptionActive = true;
                _log.Write("TRIGGER_SIGNAL_BOUND", "Component=cameratrigger|Signal=trigger|LastValue=" + _lastTriggerValue
                    + "|Event=IOSignalValueChanged|RisingEdgeOnly=true");
            }
            catch (Exception exception)
            {
                _triggerSubscriptionActive = false;
                _log.WriteException("TRIGGER_SUBSCRIBE_EXCEPTION", exception);
            }
        }

        private void UnbindTriggerSignal()
        {
            if (_triggerComponent != null && _triggerValueChangedHandler != null)
            {
                try
                {
                    _triggerComponent.IOSignalValueChanged -= _triggerValueChangedHandler;
                    _log.Write("TRIGGER_SIGNAL_UNBOUND", "Component=cameratrigger|Signal=trigger");
                }
                catch (Exception exception)
                {
                    _log.WriteException("TRIGGER_UNSUBSCRIBE_EXCEPTION", exception);
                }
            }
            _triggerComponent = null;
            _triggerSignal = null;
            _triggerValueChangedHandler = null;
            _triggerSubscriptionActive = false;
        }

        private void OnTriggerValueChanged(IOSignalChangedEventArgs e)
        {
            if (!_triggerSubscriptionActive)
                return;
            if (e == null || e.Signal == null)
            {
                _log.Write("TRIGGER_EVENT_IGNORED", "EventArgs or Signal was null.");
                return;
            }
            if (!Object.ReferenceEquals(e.Signal, _triggerSignal))
            {
                _log.Write("TRIGGER_EVENT_IGNORED", "Signal identity did not match the subscribed trigger.");
                return;
            }

            int newValue;
            try
            {
                object v = e.Signal.GetType().GetProperty("Value").GetValue(e.Signal, null);
                newValue = v == null ? 0 : Convert.ToInt32(v);
            }
            catch (Exception exception)
            {
                _log.WriteException("TRIGGER_VALUE_READ_EXCEPTION", exception);
                return;
            }

            int oldValue = _lastTriggerValue;
            _lastTriggerValue = newValue;

            _log.Write("TRIGGER_VALUE_CHANGED", "Old=" + oldValue + "|New=" + newValue + "|ThreadId=" + Thread.CurrentThread.ManagedThreadId);

            // Rising edge: 0 -> 1
            if (oldValue == 0 && newValue == 1)
            {
                _log.Write("TRIGGER_RISING_EDGE", "0->1 detected; queueing second-view capture.");
                CaptureOnRisingEdge();
            }
        }

        private void CaptureOnRisingEdge()
        {
            // The IOSignalValueChanged callback fires on the UI thread (verified), so a synchronous capture is safe.
            try
            {
                TryQueueScreenshot("signal-rising-edge");
            }
            catch (Exception exception)
            {
                _log.WriteException("CAPTURE_ON_RISING_EDGE_EXCEPTION", exception);
            }
        }

        private void CaptureScreenshotNow()
        {
            try
            {
                LogControlState("BEFORE_SCREENSHOT");
                LogProjectDirty("BEFORE_SCREENSHOT");
                LogWindowState("BEFORE_SCREENSHOT");
                if (!_initialized || !_graphicControl.IsHandleCreated)
                {
                    _log.Write("SCREENSHOT_NOT_ATTEMPTED", "Lifecycle prerequisites changed before callback; no screenshot was taken.");
                    return;
                }

                _log.Write("SCREENSHOT_CAPTURE_STARTED", "Source=second GraphicControl.ScreenShot()"
                    + "|IsVisible=" + _documentWindow.IsVisible
                    + "|ActiveTab=" + _documentWindow.ActiveTab);

                string targetDirectory =
                    Environment.GetEnvironmentVariable("YOLO_SCREENSHOT_DIR")
                    ?? @"C:\Users\Administrator\Desktop\数据集素材";
                Directory.CreateDirectory(targetDirectory);

                // 纯数字递增编号：1.png / 2.png / 3.png ...。
                // 首次调用时扫描目录中已存在的 <N>.png，取最大编号 +1；后续每次递增。
                // 通过 File.Exists 兜底跳过已被占用的编号，保证绝不覆盖已有截图。
                string fileName = GetNextFrameFileName(targetDirectory);
                string pngPath = Path.Combine(targetDirectory, fileName);

                using (Bitmap bitmap = _graphicControl.ScreenShot())
                {
                    if (bitmap == null)
                        throw new InvalidOperationException("GraphicControl.ScreenShot() returned null.");
                    bitmap.Save(pngPath, ImageFormat.Png);
                    _log.Write("SCREENSHOT_SAVED", "Source=second GraphicControl.ScreenShot()|Path=" + pngPath
                        + "|Width=" + bitmap.Width + "|Height=" + bitmap.Height);
                }

                FileInfo png = new FileInfo(pngPath);
                string hash = RuntimeDependencyGate.ComputeSha256(pngPath);
                _log.Write("SCREENSHOT_FILE", "Exists=" + png.Exists + "|Length=" + png.Length + "|SHA256=" + hash
                    + "|SavedTo=Desktop dataset material folder");

                // 截图文件已完整落盘（Save 同步返回 + 上面 Exists/SHA256 二次确认），
                // 此时才触发一次 YOLO 推理，保证推理读取到的是已写入完成的文件。
                LaunchInference(pngPath);
            }
            catch (Exception exception)
            {
                _log.Write("SCREENSHOT_FAILED", "Exception=" + exception.GetType().Name + "|Message=" + exception.Message);
                _log.WriteException("SCREENSHOT_EXCEPTION", exception);
            }
            finally
            {
                try
                {
                    LogProjectDirty("AFTER_SCREENSHOT_ATTEMPT");
                }
                catch (Exception dirtyException)
                {
                    _log.WriteException("PROJECT_DIRTY_OBSERVATION_EXCEPTION", dirtyException);
                }
            }
        }

        // 计算下一次截图应使用的纯数字文件名（如 "1.png"、"2.png"）。
        // 首次调用扫描目录中已有的 <N>.png，取最大编号 +1（程序重启后从下一个编号继续）；
        // 后续调用在内存计数上递增。通过 File.Exists 兜底跳过已被占用的编号，保证不覆盖已有截图。
        private string GetNextFrameFileName(string targetDirectory)
        {
            lock (_frameNumberSync)
            {
                if (_nextFrameNumber < 0)
                {
                    int maxExisting = 0;
                    try
                    {
                        string[] existing = Directory.GetFiles(targetDirectory, "*.png");
                        foreach (string f in existing)
                        {
                            string name = Path.GetFileNameWithoutExtension(f);
                            int n;
                            if (int.TryParse(name, out n) && n > maxExisting)
                                maxExisting = n;
                        }
                    }
                    catch (Exception scanException)
                    {
                        _log.Write("FRAME_NUMBER_SCAN_EXCEPTION", "Message=" + scanException.Message);
                    }
                    _nextFrameNumber = maxExisting;
                }

                // 递增并兜底跳过已占用的编号（避免并发或历史残留导致的覆盖）。
                while (true)
                {
                    _nextFrameNumber++;
                    string candidate = _nextFrameNumber.ToString() + ".png";
                    string candidatePath = Path.Combine(targetDirectory, candidate);
                    if (!File.Exists(candidatePath))
                    {
                        _log.Write("FRAME_NUMBER_ASSIGNED", "FrameNumber=" + _nextFrameNumber);
                        return candidate;
                    }
                }
            }
        }

        // 在截图文件保存完成后，异步启动一次 Python 推理子进程（YOLO + H_top 坐标转换）。
        // 设计约束：不阻塞 UI 线程（不 WaitForExit）、一次截图只启动一次、中文/空格路径用双引号包裹、
        // 推理失败不影响后续截图。退出码/输出通过 Exited 事件异步读取。
        private void LaunchInference(string imagePath)
        {
            string frameId;
            try
            {
                frameId = Path.GetFileNameWithoutExtension(imagePath);
            }
            catch (Exception exception)
            {
                _log.WriteException("INFERENCE_FRAME_ID_EXCEPTION", exception);
                return;
            }

            // 去重：同一 FrameID（同一张截图）只启动一次推理。
            lock (_inferenceSync)
            {
                if (String.Equals(_lastInferenceFrameId, frameId, StringComparison.Ordinal))
                {
                    _log.Write("INFERENCE_SKIPPED", "Reason=DuplicateFrameId|FrameId=" + frameId);
                    return;
                }
                _lastInferenceFrameId = frameId;
            }

            Process process = null;
            try
            {
                ProcessStartInfo psi = new ProcessStartInfo();
                psi.FileName = InferencePython;
                psi.Arguments = "\"" + InferenceScript + "\" \"" + imagePath + "\"";
                psi.UseShellExecute = false;
                psi.CreateNoWindow = true;
                psi.RedirectStandardOutput = true;
                psi.RedirectStandardError = true;

                process = new Process();
                process.StartInfo = psi;
                process.EnableRaisingEvents = true;

                // 捕获异步事件：闭包捕获 process 与 frameId，读取退出码/stdout/stderr。
                Process captured = process;
                string capturedFrameId = frameId;
                string capturedImagePath = imagePath;

                DataReceivedEventHandler onOut = delegate(object sender, DataReceivedEventArgs args)
                {
                    if (args.Data != null && args.Data.Length > 0)
                        _log.Write("INFERENCE_STDOUT", "FrameId=" + capturedFrameId + "|Data=" + args.Data);
                };
                DataReceivedEventHandler onErr = delegate(object sender, DataReceivedEventArgs args)
                {
                    if (args.Data != null && args.Data.Length > 0)
                        _log.Write("INFERENCE_STDERR", "FrameId=" + capturedFrameId + "|Data=" + args.Data);
                };
                process.OutputDataReceived += onOut;
                process.ErrorDataReceived += onErr;

                process.Exited += delegate(object sender, EventArgs args)
                {
                    try
                    {
                        int code = captured.HasExited ? captured.ExitCode : -1;
                        _log.Write("INFERENCE_EXITED", "FrameId=" + capturedFrameId
                            + "|ExitCode=" + code
                            + "|Image=" + capturedImagePath);

                        // 推理结束后，读取推理 JSON，提取工件世界坐标，换算后写回机器人抓取点。
                        if (code == 0)
                        {
                            ConsumeInferenceResult(capturedImagePath, capturedFrameId);
                        }
                    }
                    catch (Exception ex)
                    {
                        _log.WriteException("INFERENCE_EXITED_HANDLER_EXCEPTION", ex);
                    }
                    finally
                    {
                        try { captured.Dispose(); }
                        catch (Exception) { }
                    }
                };

                if (process.Start())
                {
                    try
                    {
                        process.BeginOutputReadLine();
                        process.BeginErrorReadLine();
                    }
                    catch (Exception beginException)
                    {
                        _log.WriteException("INFERENCE_BEGIN_READ_EXCEPTION", beginException);
                    }
                    _log.Write("INFERENCE_STARTED", "FrameId=" + frameId
                        + "|Python=" + InferencePython
                        + "|Script=" + InferenceScript
                        + "|Image=" + imagePath);
                }
                else
                {
                    _log.Write("INFERENCE_START_FAILED", "FrameId=" + frameId + "|Process.Start returned false.");
                    try { process.Dispose(); }
                    catch (Exception) { }
                }
            }
            catch (Exception exception)
            {
                _log.Write("INFERENCE_LAUNCH_EXCEPTION", "FrameId=" + frameId
                    + "|Exception=" + exception.GetType().Name + "|Message=" + exception.Message);
                _log.WriteException("INFERENCE_LAUNCH_EXCEPTION", exception);
                if (process != null)
                {
                    try { process.Dispose(); }
                    catch (Exception) { }
                }
            }
        }

        // =====================================================================
        // 推理结果消费：读 JSON -> 提取 world_bottom_center -> 坐标换算 -> 写回机器人
        // =====================================================================
        // 坐标写回方式：RAPID Socket。由本插件把坐标以文本行发给控制器上 RAPID 程序
        // 正在监听的 Socket 服务端口（见程序侧 SocketServer）。坐标单位与坐标变换见
        // 下面的 TransformWorldToRobot。
        private const string RobotSocketHost = "127.0.0.1";
        private const int RobotSocketPort = 5000;

        private void ConsumeInferenceResult(string imagePath, string frameId)
        {
            try
            {
                // 1. 推理脚本会在截图同目录写出同名 .json
                string jsonPath = Path.ChangeExtension(imagePath, ".json");
                if (!File.Exists(jsonPath))
                {
                    _log.Write("INFERENCE_JSON_MISSING", "FrameId=" + frameId + "|Json=" + jsonPath);
                    return;
                }

                // 2. 读取 JSON，拿到世界坐标（米制，Z 平面由标定决定）
                string jsonText = File.ReadAllText(jsonPath, Encoding.UTF8);
                double wx, wy;
                if (!TryExtractWorldCenter(jsonText, out wx, out wy))
                {
                    _log.Write("INFERENCE_NO_WORLD_CENTER", "FrameId=" + frameId + "|Json=" + jsonPath);
                    return;
                }

                // 3. 世界坐标（米）-> RAPID wobj0 坐标（毫米）
                double rx, ry;
                TransformWorldToRobot(wx, wy, out rx, out ry);

                // 3.1 转换结果校验：有限值、无 NaN/Infinity、在合理工作范围内。
                //     异常时禁止发送 Socket，避免把错误坐标发给机器人。
                if (double.IsNaN(rx) || double.IsNaN(ry) || double.IsInfinity(rx) || double.IsInfinity(ry))
                {
                    _log.Write("COORD_TRANSFORM_INVALID", "FrameId=" + frameId
                        + "|WorldX=" + wx + "|WorldY=" + wy
                        + "|RobotX_mm=" + rx + "|RobotY_mm=" + ry
                        + "|原因=转换结果含 NaN/Infinity，已阻止发送");
                    return;
                }

                // 合理工作范围（机器人基座坐标，毫米）：IRB2600 工作半径约 1650mm，
                // 传送带抓取区大致 X∈[600,1600], Y∈[-1000,600]。放宽到保守边界。
                const double minX = -500.0, maxX = 2500.0;
                const double minY = -2000.0, maxY = 2000.0;
                if (rx < minX || rx > maxX || ry < minY || ry > maxY)
                {
                    _log.Write("COORD_TRANSFORM_OUT_OF_RANGE", "FrameId=" + frameId
                        + "|WorldX=" + wx + "|WorldY=" + wy
                        + "|RobotX_mm=" + rx + "|RobotY_mm=" + ry
                        + "|范围=[" + minX + "," + maxX + "]x[" + minY + "," + maxY + "]，已阻止发送");
                    return;
                }

                _log.Write("COORD_TRANSFORM", "FrameId=" + frameId
                    + "|WorldX=" + wx + "|WorldY=" + wy
                    + "|RobotX_mm=" + rx + "|RobotY_mm=" + ry);

                // 4. 通过 Socket 发给 RAPID 程序
                SendGrabCoordToRobot(frameId, rx, ry);
            }
            catch (Exception ex)
            {
                _log.WriteException("CONSUME_INFERENCE_EXCEPTION", ex);
            }
        }

        // 从 infer_one.py 输出的 JSON 里提取第一个检测结果的 world_bottom_center.x/y。
        // 用简单字符串解析，避免引入 JSON 库依赖（插件未引用 Newtonsoft.Json）。
        private bool TryExtractWorldCenter(string jsonText, out double wx, out double wy)
        {
            wx = 0; wy = 0;
            try
            {
                int idx = jsonText.IndexOf("\"world_bottom_center\"", StringComparison.Ordinal);
                if (idx < 0) return false;
                // 定位该对象里的 "x": 和 "y":
                int xIdx = jsonText.IndexOf("\"x\"", idx, StringComparison.Ordinal);
                int yIdx = jsonText.IndexOf("\"y\"", idx, StringComparison.Ordinal);
                if (xIdx < 0 || yIdx < 0) return false;

                string xSeg = jsonText.Substring(xIdx + 3);
                string ySeg = jsonText.Substring(yIdx + 3);

                wx = ParseJsonNumber(xSeg);
                wy = ParseJsonNumber(ySeg);
                return true;
            }
            catch (Exception)
            {
                return false;
            }
        }

        // 从 "x": 1.2345, 这样的片段里抠出数值。
        private static double ParseJsonNumber(string seg)
        {
            int colon = seg.IndexOf(':');
            if (colon < 0) return 0;
            string rest = seg.Substring(colon + 1).TrimStart(' ', '\t', '\r', '\n');
            var sb = new StringBuilder();
            bool started = false;
            foreach (char ch in rest)
            {
                if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.')
                {
                    sb.Append(ch);
                    started = true;
                }
                else if (started)
                {
                    break;
                }
            }
            double v;
            if (double.TryParse(sb.ToString(), System.Globalization.NumberStyles.Float,
                System.Globalization.CultureInfo.InvariantCulture, out v))
                return v;
            return 0;
        }

        // 世界坐标 -> RAPID wobj0 坐标（毫米）。
        //
        // 实测依据（2026-11-20 RobotStudio MCP 实测，非猜测）：
        //   - 机器人 IRB2600_12_165_C_01 基座 GlobalMatrix = 纯平移 (0.27978, 1.20814, 0) m，
        //     旋转 = 单位矩阵（基座坐标轴与世界坐标轴平行）。
        //   - wobj0 的 ObjectFrame/UserFrame 相对值全 0，但其 GlobalMatrix = 机器人基座平移，
        //     即 wobj0 原点 = 机器人基座，而非世界原点。
        //   - 铁证：pGrab 示教点 (1033.05, -2.92, 402.78) 按"基座坐标"解释后世界位
        //     (1.31283, 1.20522, 0.40278) 与实测 tool0.Frame GlobalMatrix 平移
        //     (1.31281, 1.20522, 0.40232) 差异仅 0.02~0.46 mm。
        //   - 因此 RAPID 坐标 = 世界坐标经 wobj0 逆变换后 × 1000，而非简单 × 1000。
        //
        // 实现：用 wobj0 的完整齐次矩阵（Matrix4）做 Inverse + MultiplyPoint，
        //   同时处理平移与旋转，不写死减偏移、不假设 ModelBaseFrame=单位矩阵。
        private void TransformWorldToRobot(double wx, double wy, out double rx, out double ry)
        {
            rx = double.NaN;
            ry = double.NaN;

            // 世界坐标（米）。Z 平面由标定决定（当前底面 Z=0.05 m）。
            var pWorld = new Vector3(wx, wy, 0.05);

            // 读取 wobj0 的完整变换矩阵（世界 -> wobj0 局部）。
            Matrix4 wobj0World;
            if (!TryGetWobj0WorldMatrix(out wobj0World))
            {
                _log.Write("COORD_TRANSFORM_NO_WOBJ0", "无法读取 wobj0 矩阵，取消坐标转换");
                return;
            }

            // P_rapid(m) = Inverse(T_world_wobj0) × P_world(m)
            Matrix4 wobj0Inv = wobj0World.Inverse();
            Vector3 pLocal = wobj0Inv.MultiplyPoint(pWorld);

            // 米 -> 毫米。
            double bx = pLocal.x * 1000.0;
            double by = pLocal.y * 1000.0;

            // TCP 抓取点相对工件顶面中心的固定偏移（待实测微调，单位毫米）。
            const double tcpOffsetX = 0.0;
            const double tcpOffsetY = 0.0;

            rx = bx + tcpOffsetX;
            ry = by + tcpOffsetY;
        }

        // 读取当前 RAPID 实际使用的 wobj0 的完整变换矩阵（世界位姿）。
        // 返回 true 表示成功；失败时返回 false 并由调用方中止发送，避免发送错误坐标。
        private bool TryGetWobj0WorldMatrix(out Matrix4 worldMatrix)
        {
            worldMatrix = Matrix4.Identity;
            try
            {
                if (_station == null)
                {
                    _log.Write("COORD_TRANSFORM_NO_STATION", "当前无活动工作站");
                    return false;
                }

                // 找到机器人 Mechanism，读取其 RAPID Task 的 ActiveWorkObject。
                Mechanism mech = null;
                foreach (GraphicComponent go in _station.GraphicComponents)
                {
                    Mechanism m = go as Mechanism;
                    if (m != null)
                    {
                        mech = m;
                        break;
                    }
                }
                if (mech == null)
                {
                    _log.Write("COORD_TRANSFORM_NO_MECH", "工作站中未找到机器人 Mechanism");
                    return false;
                }

                var task = mech.Task;
                if (task == null)
                {
                    _log.Write("COORD_TRANSFORM_NO_TASK", "机器人无 RAPID Task");
                    return false;
                }

                var wobj = task.ActiveWorkObject;
                if (wobj == null)
                {
                    _log.Write("COORD_TRANSFORM_NO_WOBJ", "ActiveWorkObject 为 null");
                    return false;
                }

                // UserFrame 表示 wobj 用户坐标系；GlobalMatrix 给出该坐标系的世界位姿。
                var ufProp = wobj.GetType().GetProperty("UserFrame");
                if (ufProp == null)
                {
                    _log.Write("COORD_TRANSFORM_NO_USERFRAME", "WorkObject 无 UserFrame 属性");
                    return false;
                }
                var userFrame = ufProp.GetValue(wobj, null);
                if (userFrame == null)
                {
                    _log.Write("COORD_TRANSFORM_UF_NULL", "UserFrame 为 null");
                    return false;
                }
                var gmProp = userFrame.GetType().GetProperty("GlobalMatrix");
                if (gmProp == null)
                {
                    _log.Write("COORD_TRANSFORM_NO_GM", "UserFrame 无 GlobalMatrix 属性");
                    return false;
                }

                object gmObj = gmProp.GetValue(userFrame, null);
                if (gmObj == null)
                {
                    _log.Write("COORD_TRANSFORM_GM_NULL", "UserFrame GlobalMatrix 为 null");
                    return false;
                }
                worldMatrix = (Matrix4)gmObj;
                if (worldMatrix.IsNaN)
                {
                    _log.Write("COORD_TRANSFORM_GM_NAN", "UserFrame GlobalMatrix 含 NaN");
                    return false;
                }

                return true;
            }
            catch (Exception ex)
            {
                _log.WriteException("COORD_TRANSFORM_GET_WOBJ_EXCEPTION", ex);
                worldMatrix = Matrix4.Identity;
                return false;
            }
        }

        // 通过 TCP 把抓取坐标发给 RAPID 程序（SocketServer）。格式："X,Y" 一行，单位毫米。
        private void SendGrabCoordToRobot(string frameId, double rx, double ry)
        {
            try
            {
                string payload = rx.ToString("0.000", System.Globalization.CultureInfo.InvariantCulture)
                    + "," + ry.ToString("0.000", System.Globalization.CultureInfo.InvariantCulture);

                using (System.Net.Sockets.TcpClient client = new System.Net.Sockets.TcpClient())
                {
                    // 连接超时 2 秒，避免卡 UI
                    var ar = client.BeginConnect(RobotSocketHost, RobotSocketPort, null, null);
                    if (!ar.AsyncWaitHandle.WaitOne(2000))
                    {
                        _log.Write("COORD_SEND_TIMEOUT", "FrameId=" + frameId + "|NoRobotSocketListener");
                        return;
                    }
                    client.EndConnect(ar);
                    client.NoDelay = true;

                    using (var stream = client.GetStream())
                    {
                        byte[] data = Encoding.ASCII.GetBytes(payload + "\n");
                        stream.Write(data, 0, data.Length);
                        stream.Flush();
                    }
                }
                _log.Write("COORD_SENT", "FrameId=" + frameId + "|Payload=" + payload
                    + "|Host=" + RobotSocketHost + "|Port=" + RobotSocketPort);
            }
            catch (Exception ex)
            {
                _log.WriteException("COORD_SEND_EXCEPTION", ex);
            }
        }

        private void LogProjectDirty(string eventName)
        {
            _log.Write("PROJECT_DIRTY_OBSERVATION", "Event=" + eventName + "|StationIsDirty=" + (_station == null ? "<no-station>" : _station.IsDirty.ToString()));
        }

        private void LogControlState(string eventName)
        {
            if (_graphicControl == null)
            {
                _log.Write("CONTROL_STATE", "Event=" + eventName + "|GraphicControl=<null>");
                return;
            }

            string parent = _graphicControl.Parent == null ? "<null>" : _graphicControl.Parent.GetType().FullName;
            _log.Write("CONTROL_STATE", "Event=" + eventName
                + "|HandleCreated=" + _graphicControl.IsHandleCreated
                + "|Handle=" + (_graphicControl.IsHandleCreated ? _graphicControl.Handle.ToString() : "<none>")
                + "|Width=" + _graphicControl.Width
                + "|Height=" + _graphicControl.Height
                + "|Parent=" + parent
                + "|InitializedObserved=" + _initialized);
        }

        private void LogWindowState(string eventName)
        {
            if (_documentWindow == null)
            {
                _log.Write("WINDOW_STATE", "Event=" + eventName + "|DocumentWindow=<null>");
                return;
            }

            _log.Write("WINDOW_STATE", "Event=" + eventName
                + "|Id=" + _documentWindow.Id
                + "|Registered=" + UIEnvironment.Windows.Contains(_documentWindow)
                + "|Visible=" + _documentWindow.Visible
                + "|IsVisible=" + _documentWindow.IsVisible
                + "|ActiveWindow=" + Object.ReferenceEquals(Window.ActiveWindow, _documentWindow));
        }
    }

    internal static class RuntimeDependencyGate
    {
        private static readonly string ExpectedHostPath =
            Environment.GetEnvironmentVariable("ROBOTSTUDIO_BIN64_EXE")
            ?? @"D:\robot\Bin64\RobotStudio.exe";
        private const string ExpectedHostVersion = "6.8.8148.134";
        private static readonly string Bin64 =
            Environment.GetEnvironmentVariable("ROBOTSTUDIO_BIN64")
            ?? @"D:\robot\Bin64";

        private sealed class Baseline
        {
            public string FileName;
            public string FullName;
            public string Sha256;
            public Assembly LoadedAssembly;
        }

        public static bool CheckAndLog(ProbeLogger log)
        {
            List<Baseline> baseline = new List<Baseline>
            {
                new Baseline { FileName = "ABB.Robotics.Math.dll", FullName = "ABB.Robotics.Math, Version=6.8.8148.134, Culture=neutral, PublicKeyToken=null", Sha256 = "7A3468B3CC3451709B13EF4A235593542924094AD0ABFD1292B0F39070E65930", LoadedAssembly = typeof(Vector3).Assembly },
                new Baseline { FileName = "ABB.Robotics.RobotStudio.dll", FullName = "ABB.Robotics.RobotStudio, Version=6.8.8148.134, Culture=neutral, PublicKeyToken=null", Sha256 = "A765CC05948CC05C97F6D1A93FA788F1A0B76ED95C8B2F0037EACAE4E32EB6D1", LoadedAssembly = typeof(Project).Assembly },
                new Baseline { FileName = "ABB.Robotics.RobotStudio.Stations.dll", FullName = "ABB.Robotics.RobotStudio.Stations, Version=6.8.8148.134, Culture=neutral, PublicKeyToken=null", Sha256 = "7FC0FEA5F4B07B52EB96953B5F020DC6ED0EF778B11D672330306BE431200CDA", LoadedAssembly = typeof(GraphicControl).Assembly },
                new Baseline { FileName = "ABB.Robotics.RobotStudio.Environment.dll", FullName = "ABB.Robotics.RobotStudio.Environment, Version=6.8.8148.134, Culture=neutral, PublicKeyToken=null", Sha256 = "2BBA85489CAD4176A1E75F5126186BF4177B5DC276143CEE133E6F6458713BAF", LoadedAssembly = typeof(UIEnvironment).Assembly }
            };

            List<string> failures = new List<string>();
            bool is64Bit = System.Environment.Is64BitProcess;
            string hostPath = "<unavailable>";
            string hostVersion = "<unavailable>";
            try
            {
                Process process = Process.GetCurrentProcess();
                if (process.MainModule != null)
                {
                    hostPath = Path.GetFullPath(process.MainModule.FileName);
                    hostVersion = FileVersionInfo.GetVersionInfo(hostPath).FileVersion;
                }
            }
            catch (Exception exception)
            {
                failures.Add("Host process identity could not be read: " + exception.Message);
            }

            log.Write("RUNTIME_HOST_GATE", "Is64BitProcess=" + is64Bit + "|Executable=" + hostPath + "|FileVersion=" + hostVersion);
            if (!is64Bit)
                failures.Add("Host process is not x64.");
            if (!PathsEqual(hostPath, ExpectedPath(ExpectedHostPath)) || !String.Equals(hostVersion, ExpectedHostVersion, StringComparison.Ordinal))
                failures.Add("Host process path/version does not match the RobotStudio 6.08 Bin64 baseline.");

            Assembly[] loadedAssemblies = AppDomain.CurrentDomain.GetAssemblies();
            foreach (Baseline item in baseline)
            {
                string expectedPath = Path.GetFullPath(Path.Combine(Bin64, item.FileName));
                string location = "<unavailable>";
                string fullName = item.LoadedAssembly == null ? "<null>" : item.LoadedAssembly.FullName;
                string version = "<unavailable>";
                string hash = "<unavailable>";
                string error = "";

                try
                {
                    if (item.LoadedAssembly == null)
                        throw new InvalidOperationException("Required ABB assembly reference did not resolve to a loaded Assembly.");
                    location = Path.GetFullPath(item.LoadedAssembly.Location);
                    version = item.LoadedAssembly.GetName().Version == null ? "<none>" : item.LoadedAssembly.GetName().Version.ToString();
                    if (File.Exists(location))
                        hash = ComputeSha256(location);
                    else
                        throw new FileNotFoundException("Loaded ABB assembly file was not found at Assembly.Location.", location);

                    Assembly[] sameName = loadedAssemblies.Where(a => String.Equals(a.GetName().Name, item.LoadedAssembly.GetName().Name, StringComparison.OrdinalIgnoreCase)).ToArray();
                    if (sameName.Length != 1 || !Object.ReferenceEquals(sameName[0], item.LoadedAssembly))
                        failures.Add(item.FileName + " has an unexpected duplicate or ambiguous loaded assembly identity.");
                }
                catch (Exception exception)
                {
                    error = exception.ToString();
                    failures.Add(item.FileName + " could not be verified: " + exception.Message);
                }

                log.Write("ABB_ASSEMBLY", "FullName=" + fullName
                    + "|Version=" + version
                    + "|Location=" + location
                    + "|ExpectedLocation=" + expectedPath
                    + "|SHA256=" + hash
                    + "|ExpectedSHA256=" + item.Sha256
                    + "|ReadError=" + error);

                if (!String.Equals(fullName, item.FullName, StringComparison.Ordinal))
                    failures.Add(item.FileName + " FullName does not match Bin64 baseline.");
                if (!PathsEqual(location, expectedPath))
                    failures.Add(item.FileName + " Assembly.Location is not the expected Bin64 path.");
                if (!String.Equals(hash, item.Sha256, StringComparison.OrdinalIgnoreCase))
                    failures.Add(item.FileName + " SHA-256 does not match Bin64 baseline.");
            }

            foreach (string failure in failures)
                log.Write("RUNTIME_GATE_FAILURE", failure);

            log.Write("RUNTIME_GATE_RESULT", failures.Count == 0 ? "PASS" : "FAIL|FailureCount=" + failures.Count);
            return failures.Count == 0;
        }

        public static string ComputeSha256(string path)
        {
            using (FileStream stream = File.Open(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite | FileShare.Delete))
            using (SHA256 sha256 = SHA256.Create())
            {
                byte[] digest = sha256.ComputeHash(stream);
                return BitConverter.ToString(digest).Replace("-", String.Empty);
            }
        }

        private static string ExpectedPath(string path)
        {
            return Path.GetFullPath(path);
        }

        private static bool PathsEqual(string left, string right)
        {
            if (String.IsNullOrEmpty(left) || String.IsNullOrEmpty(right)
                || String.Equals(left, "<unavailable>", StringComparison.Ordinal))
                return false;
            return String.Equals(Path.GetFullPath(left), Path.GetFullPath(right), StringComparison.OrdinalIgnoreCase);
        }
    }

    internal sealed class ProbeLogger
    {
        private readonly object _sync = new object();
        private readonly StreamWriter _writer;

        public string FilePath { get; private set; }

        public ProbeLogger(string filePath)
        {
            FilePath = filePath;
            _writer = new StreamWriter(new FileStream(filePath, FileMode.CreateNew, FileAccess.Write, FileShare.Read), new UTF8Encoding(true));
            _writer.AutoFlush = true;
        }

        public void Write(string eventName, string details)
        {
            string line = DateTimeOffset.Now.ToString("o") + "\t" + Clean(eventName) + "\t" + Clean(details);
            lock (_sync)
            {
                _writer.WriteLine(line);
            }
        }

        public void WriteException(string eventName, Exception exception)
        {
            Write(eventName, exception == null ? "<null exception>" : exception.ToString());
        }

        private static string Clean(string value)
        {
            if (value == null)
                return "";
            return value.Replace("\r", "\\r").Replace("\n", "\\n").Replace("\t", "\\t");
        }
    }
}









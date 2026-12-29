using System;
using System.IO;
using System.Reflection;
using UnityEngine;

namespace VectorTrajectories.Core
{
    /// <summary>
    /// Global VectorTrajectories user settings saved cleanly to PluginData/settings.cfg
    /// (immune to ModuleManager cache invalidation).
    /// </summary>
    public sealed class TrajectoriesSettings
    {
        public static TrajectoriesSettings Instance { get; private set; }

        public bool DisplayTrajectories = true;
        public bool DisplayInFlight = false;
        public bool BodyFixedMode = true;
        public bool DisplayComplete = false;
        public bool UseCache = true;
        public bool AutoUpdateAero = true;
        public bool DefaultRetrograde = true;
        public double IntegrationStepSize = 1.5;
        public int MaxPatchCount = 4;
        public bool OverrideLegacyTrajectories = true;

        private string _path;

        public static TrajectoriesSettings LoadOrCreate()
        {
            if (Instance != null) return Instance;
            Instance = new TrajectoriesSettings();
            string dir = Path.Combine(
                Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location) ?? KSPUtil.ApplicationRootPath,
                "PluginData");
            if (!Directory.Exists(dir)) Directory.CreateDirectory(dir);
            Instance._path = Path.Combine(dir, "vector_trajectories.cfg");
            Instance.Load();
            return Instance;
        }

        public void Load()
        {
            try
            {
                if (!File.Exists(_path)) return;
                ConfigNode root = ConfigNode.Load(_path);
                ConfigNode n = root?.GetNode("VECTOR_TRAJECTORIES") ?? root;
                if (n == null) return;

                ReadBool(n, "DisplayTrajectories", ref DisplayTrajectories);
                ReadBool(n, "DisplayInFlight", ref DisplayInFlight);
                ReadBool(n, "BodyFixedMode", ref BodyFixedMode);
                ReadBool(n, "DisplayComplete", ref DisplayComplete);
                ReadBool(n, "UseCache", ref UseCache);
                ReadBool(n, "AutoUpdateAero", ref AutoUpdateAero);
                ReadBool(n, "DefaultRetrograde", ref DefaultRetrograde);
                ReadBool(n, "OverrideLegacyTrajectories", ref OverrideLegacyTrajectories);
                if (n.HasValue("IntegrationStepSize") && double.TryParse(n.GetValue("IntegrationStepSize"), out double dt))
                    IntegrationStepSize = Math.Max(0.25, Math.Min(5.0, dt));
                if (n.HasValue("MaxPatchCount") && int.TryParse(n.GetValue("MaxPatchCount"), out int mp))
                    MaxPatchCount = Math.Max(1, Math.Min(4, mp));
            }
            catch (Exception ex)
            {
                Debug.LogWarning("[VectorTrajectories] Settings load warning: " + ex.Message);
            }
        }

        public void Save()
        {
            try
            {
                var n = new ConfigNode("VECTOR_TRAJECTORIES");
                n.AddValue("DisplayTrajectories", DisplayTrajectories.ToString());
                n.AddValue("DisplayInFlight", DisplayInFlight.ToString());
                n.AddValue("BodyFixedMode", BodyFixedMode.ToString());
                n.AddValue("DisplayComplete", DisplayComplete.ToString());
                n.AddValue("UseCache", UseCache.ToString());
                n.AddValue("AutoUpdateAero", AutoUpdateAero.ToString());
                n.AddValue("DefaultRetrograde", DefaultRetrograde.ToString());
                n.AddValue("IntegrationStepSize", IntegrationStepSize.ToString("0.###"));
                n.AddValue("MaxPatchCount", MaxPatchCount.ToString());
                n.AddValue("OverrideLegacyTrajectories", OverrideLegacyTrajectories.ToString());
                var root = new ConfigNode();
                root.AddNode(n);
                root.Save(_path);
            }
            catch (Exception ex)
            {
                Debug.LogWarning("[VectorTrajectories] Settings save warning: " + ex.Message);
            }
        }

        private static void ReadBool(ConfigNode n, string key, ref bool target)
        {
            if (n.HasValue(key) && bool.TryParse(n.GetValue(key), out bool v))
                target = v;
        }
    }
}

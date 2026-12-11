// TEMP: Reproducer for a crash on process exit, see exit_crash_app/Program.cs.
// Starts the app several times as a subprocess while xunit runs the other
// test classes in parallel in this process.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using Xunit;

namespace RCLdotnetTests
{
    public sealed class TestProcessExit
    {
        private const string AppName = "test_exit_crash_app";
        private const int Runs = 30;

        [Fact]
        public void TestExitAfterInit() => RunAppRepeatedly("init", null);

        [Fact]
        public void TestExitWithNode() => RunAppRepeatedly("node", null);

        [Fact]
        public void TestExitWithEntities() => RunAppRepeatedly("entities", null);

        [Fact]
        public void TestExitWithEntitiesOtherDomain() => RunAppRepeatedly("entities", "42");

        [Fact]
        public void TestExitWithEntitiesCleanup() => RunAppRepeatedly("entities-cleanup", null);

        private static void RunAppRepeatedly(string mode, string domainId)
        {
            string app = FindApp();
            var exitCodes = new List<int>();
            string firstFailureOutput = null;

            for (int i = 0; i < Runs; i++)
            {
                var startInfo = new ProcessStartInfo
                {
                    FileName = "dotnet",
                    UseShellExecute = false,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                };
                startInfo.ArgumentList.Add(app);
                startInfo.ArgumentList.Add(mode);
                if (domainId != null)
                {
                    startInfo.Environment["ROS_DOMAIN_ID"] = domainId;
                }

                using (var process = Process.Start(startInfo))
                {
                    var stderrTask = process.StandardError.ReadToEndAsync();
                    string stdout = process.StandardOutput.ReadToEnd();
                    Assert.True(process.WaitForExit(30000), "App didn't exit in time.");
                    exitCodes.Add(process.ExitCode);
                    if (process.ExitCode != 0 && firstFailureOutput == null)
                    {
                        firstFailureOutput = $"stdout:\n{stdout}\nstderr:\n{stderrTask.Result}";
                    }
                }
            }

            Assert.True(exitCodes.All(code => code == 0),
                $"mode={mode} domain={domainId ?? "<inherited>"} exit codes: {string.Join(" ", exitCodes)}\n{firstFailureOutput}");
        }

        private static string FindApp()
        {
            string searchRoot = AppContext.BaseDirectory;

            string app = Directory
                .EnumerateFiles(searchRoot, AppName + ".dll", SearchOption.AllDirectories)
                .Where(path => File.Exists(Path.ChangeExtension(path, ".runtimeconfig.json")))
                .OrderByDescending(path => File.GetLastWriteTimeUtc(path))
                .FirstOrDefault();

            Assert.True(app != null, $"Couldn't find {AppName}.dll below {searchRoot}.");
            return app;
        }
    }
}

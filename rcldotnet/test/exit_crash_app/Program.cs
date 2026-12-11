// TEMP: Reproducer for a crash on process exit (SIGSEGV in a Fast DDS
// thread), independent of the parameter code of PR #141.
//
// The app creates ROS entities and returns from Main without destroying them
// and without calling RCLdotnet.Shutdown().
//
// Modes (first argument):
// - init:   only RCLdotnet.Init()
// - node:   Init() and one node
// - entities: node with publisher, subscription and service (similar to the
//           parameter services and parameter event publisher of PR #141)

using System;
using ROS2;

namespace RCLdotnetTests.ExitCrashApp
{
    public static class Program
    {
        public static int Main(string[] args)
        {
            string mode = args.Length > 0 ? args[0] : "node";

            RCLdotnet.Init();

            if (mode == "node" || mode == "entities")
            {
                Node node = RCLdotnet.CreateNode("exit_crash_test_node");

                if (mode == "entities")
                {
                    node.CreatePublisher<std_msgs.msg.String>("exit_crash_topic");
                    node.CreateSubscription<std_msgs.msg.String>("exit_crash_topic", msg => { });
                    node.CreateService<test_msgs.srv.BasicTypes, test_msgs.srv.BasicTypes_Request, test_msgs.srv.BasicTypes_Response>(
                        "exit_crash_service", (request, response) => { });
                }
            }

            Console.WriteLine($"done: {mode}");
            return 0;
        }
    }
}

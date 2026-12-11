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
// - entities-cleanup: like entities, but destroys all entities and the node
//           and calls RCLdotnet.Shutdown() before returning from Main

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

            bool withEntities = mode == "entities" || mode == "entities-cleanup";
            if (mode == "node" || withEntities)
            {
                Node node = RCLdotnet.CreateNode("exit_crash_test_node");

                if (withEntities)
                {
                    var publisher = node.CreatePublisher<std_msgs.msg.String>("exit_crash_topic");
                    var subscription = node.CreateSubscription<std_msgs.msg.String>("exit_crash_topic", msg => { });
                    var service = node.CreateService<test_msgs.srv.BasicTypes, test_msgs.srv.BasicTypes_Request, test_msgs.srv.BasicTypes_Response>(
                        "exit_crash_service", (request, response) => { });

                    if (mode == "entities-cleanup")
                    {
                        // There is no public API for this yet, use the
                        // internal handles (the app compiles the rcldotnet
                        // sources in).
                        service.Handle.Dispose();
                        subscription.Handle.Dispose();
                        publisher.Handle.Dispose();
                        node.Handle.Dispose();
                        RCLdotnet.Shutdown();
                    }
                }
            }

            Console.WriteLine($"done: {mode}");
            return 0;
        }
    }
}

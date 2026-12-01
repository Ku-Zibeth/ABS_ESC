using System;
using System.ComponentModel;
using System.Runtime.InteropServices;

namespace Absesc
{
    // MATLAB calls this bridge; each process hosts one VS Solver instance.
    public sealed class VsSolverBridge
    {
        private readonly double[] outputs;
        private readonly int imports;
        private double currentTime;
        private long tick;
        private bool open;
        public double StepSize { get; private set; }
        public double StartTime { get; private set; }

        public VsSolverBridge(string solverDirectory, string simfile, int expectedImports, int expectedExports)
        {
            if (!SetDllDirectory(solverDirectory))
                throw new Win32Exception(Marshal.GetLastWin32Error());
            int exports;
            double start, stop, step;
            ReadConfiguration(simfile, out imports, out exports, out start, out stop, out step);
            CheckError("Reading simfile");
            if (imports != expectedImports || exports != expectedExports)
                throw new InvalidOperationException(String.Format("VS I/O mismatch. Got {0} imports, {1} exports.", imports, exports));
            StartTime = start;
            StepSize = step;
            currentTime = start;
            outputs = new double[exports];
            open = true;
            CheckError("Initializing solver");
            CopyOutputs(outputs);
        }

        public double[] Outputs()
        {
            return (double[])outputs.Clone();
        }

        public double[] Advance(double targetTime, double[] inputs)
        {
            if (!open || inputs.Length != imports || targetTime <= currentTime)
                throw new InvalidOperationException("Invalid solver time or import vector.");
            long targetTick = (long)Math.Round((targetTime - StartTime) / StepSize);
            if (Math.Abs(StartTime + targetTick * StepSize - targetTime) > 1e-8 || targetTick <= tick)
                throw new InvalidOperationException("Requested time must align with the VS Solver integration step.");
            // vs_integrate_io advances one native step per call. Hold the
            // inputs across every native step up to the co-simulation time.
            for (; tick < targetTick; )
            {
                currentTime = StartTime + (++tick) * StepSize;
                int flag = IntegrateIo(currentTime, inputs, outputs);
                CheckError("Advancing solver");
                if (flag != 0)
                    throw new InvalidOperationException(String.Format("VS Solver returned stop flag {0} at time {1:F4} s.", flag, currentTime));
            }
            return Outputs();
        }

        public void Close()
        {
            if (open)
            {
                Terminate(currentTime);
                open = false;
            }
        }

        private static void CheckError(string action)
        {
            if (ErrorOccurred() != 0)
                throw new InvalidOperationException(action + ": " + Marshal.PtrToStringAnsi(ErrorMessage()));
        }

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern bool SetDllDirectory(string path);

        [DllImport("carsim_64.dll", EntryPoint = "vs_read_configuration", CallingConvention = CallingConvention.Cdecl, CharSet = CharSet.Ansi)]
        private static extern void ReadConfiguration(string file, out int imports, out int exports,
            out double start, out double stop, out double step);

        [DllImport("carsim_64.dll", EntryPoint = "vs_copy_export_vars", CallingConvention = CallingConvention.Cdecl)]
        private static extern void CopyOutputs([Out] double[] outputs);

        [DllImport("carsim_64.dll", EntryPoint = "vs_integrate_io", CallingConvention = CallingConvention.Cdecl)]
        private static extern int IntegrateIo(double time, [In] double[] inputs, [Out] double[] outputs);

        [DllImport("carsim_64.dll", EntryPoint = "vs_terminate_run", CallingConvention = CallingConvention.Cdecl)]
        private static extern void Terminate(double time);

        [DllImport("carsim_64.dll", EntryPoint = "vs_error_occurred", CallingConvention = CallingConvention.Cdecl)]
        private static extern int ErrorOccurred();

        [DllImport("carsim_64.dll", EntryPoint = "vs_get_error_message", CallingConvention = CallingConvention.Cdecl)]
        private static extern IntPtr ErrorMessage();
    }
}

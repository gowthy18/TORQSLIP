"""
Drill-string torsional dynamics simulator: unified CLI.

Supports:
  - Baseline verification (2-DOF model physics check)
  - Single case simulation (N-DOF with PI controller)
  - Modal analysis (natural frequencies, mode shapes)
  - Grid experiment (RPM × WOB parameter sweep)
"""

import sys
sys.path.insert(0, r'c:\mech core\drill slip')

import argparse
import numpy as np
from pathlib import Path

from physics.parameters import get_default_parameters
from physics.model_2dof import derivatives, check_model_2dof
from physics.friction_model import check_friction_model


def cmd_baseline():
    """Run baseline physics verification."""
    print("\n" + "=" * 70)
    print("[INFO] Initializing 2-DOF drill-string model")
    print("=" * 70)
    
    # Load parameters
    print("[INFO] Loading default parameters...")
    params = get_default_parameters()
    print(f"  - Top-drive inertia I_top = {params.I_top} kg·m²")
    print(f"  - Bit/BHA inertia I_bit = {params.I_bit} kg·m²")
    print(f"  - Torsional stiffness k_t = {params.k_t} N·m/rad")
    print(f"  - Torsional damping c_t = {params.c_t} N·m·s/rad")
    print(f"  - Motor setpoint = {params.rpm_setpoint} RPM ({params.omega_setpoint:.4f} rad/s)")
    print(f"  - Weight on bit WOB = {params.WOB} kN")
    print(f"  - Bit radius = {params.bit_radius} m")
    print(f"  - Static friction μ_s = {params.mu_static}")
    print(f"  - Kinetic friction μ_k = {params.mu_kinetic}")
    print(f"  - Friction velocity scale = {params.friction_velocity_scale} rad/s")
    
    # Run parameter checks
    print("\n[INFO] Checking governing equations...")
    print("  - Verifying friction model...")
    try:
        check_friction_model(params)
        print("    [OK] Friction model checks passed")
    except Exception as e:
        print(f"    [ERROR] Friction model check failed: {e}")
        return 1
    
    print("  - Verifying 2-DOF model structure...")
    try:
        check_model_2dof(params)
        print("    [OK] 2-DOF model checks passed")
    except Exception as e:
        print(f"    [ERROR] 2-DOF model check failed: {e}")
        return 1
    
    # Test derivative evaluation
    print("\n[INFO] Evaluating derivatives at baseline state...")
    state_baseline = [0.0, 0.0, 0.0, 0.0]
    
    try:
        dx = derivatives(0.0, state_baseline, params)
        print(f"  Derivatives computed successfully:")
        print(f"    dθ_top/dt  = {dx[0]:.6f} rad/s")
        print(f"    dω_top/dt  = {dx[1]:.6f} rad/s²")
        print(f"    dθ_bit/dt  = {dx[2]:.6f} rad/s")
        print(f"    dω_bit/dt  = {dx[3]:.6f} rad/s²")
    except Exception as e:
        print(f"  [ERROR] Derivative evaluation failed: {e}")
        return 1
    
    # Test with non-zero state
    print("\n[INFO] Evaluating derivatives at nominal rotating state...")
    state_nominal = [0.0, 50.0, 0.0, 45.0]
    
    try:
        dx = derivatives(0.0, state_nominal, params)
        print(f"  Derivatives computed successfully:")
        print(f"    dθ_top/dt  = {dx[0]:.6f} rad/s")
        print(f"    dω_top/dt  = {dx[1]:.6f} rad/s²")
        print(f"    dθ_bit/dt  = {dx[2]:.6f} rad/s")
        print(f"    dω_bit/dt  = {dx[3]:.6f} rad/s²")
    except Exception as e:
        print(f"  [ERROR] Derivative evaluation failed: {e}")
        return 1
    
    print("\n" + "=" * 70)
    print("[OK] Model initialized successfully")
    print("=" * 70 + "\n")
    
    return 0


def cmd_simulate(rpm, wob, dof=2, time=10.0, dt_log=0.01, solver="RK45", output_dir=None):
    """Run a single closed-loop simulation."""
    print("\n" + "=" * 70)
    print(f"[INFO] Closed-loop simulation")
    print(f"       RPM={rpm}, WOB={wob} kN, DOF={dof}, time={time}s, solver={solver}")
    print("=" * 70)
    
    try:
        if dof == 2:
            from simulation.simulation import run_simulation
            print(f"[INFO] Integrating...")
            result = run_simulation(
                rpm_setpoint=rpm, wob=wob, t_end=time, dt_log=dt_log,
                method=solver, rtol=1e-7, atol=1e-9
            )
        else:
            print(f"[ERROR] DOF={dof} not yet implemented for single simulation")
            return 1
        
        if not result.success:
            print(f"[ERROR] Simulation failed: {result.solver_result.message}")
            return 1
        
        print(f"[INFO] Integration complete")
        print(f"       Time points: {len(result.t)}, Function evals: {result.solver_result.nfev}")
        print(f"       ω_bit:  mean={np.mean(result.omega_bit):.2f} rad/s, std={np.std(result.omega_bit):.4f} rad/s")
        
        # Analyze
        from analysis.steady_state import detect_steady_state
        from analysis.severity import compute_severity_metrics
        from analysis.stability import classify_stability
        
        ss = detect_steady_state(result.t, result.omega_bit)
        ss_idx = ss.start_index if ss.reached else 0
        metrics = compute_severity_metrics(result.t, result.omega_bit, result.T_friction,
                                          steady_state_start_idx=ss_idx)
        stability = classify_stability(ss.reached, metrics.normalized_velocity_variation,
                                      metrics.stick_fraction, metrics.omega_bit_std,
                                      metrics.dominant_frequency, metrics.dominant_amplitude,
                                      metrics.omega_bit_mean)
        
        print(f"\n[METRICS]")
        print(f"       Steady state:   {ss.reached}")
        print(f"       Classification: {stability.classification.value}")
        print(f"       Variation:      {metrics.normalized_velocity_variation:.4f}")
        print(f"       Stick fraction: {metrics.stick_fraction:.3f}")
        print(f"       Torque amp:     {metrics.T_friction_amplitude:.1f} N·m")
        if metrics.dominant_frequency > 0:
            print(f"       Frequency:      {metrics.dominant_frequency:.2f} Hz")
        
        # Save plot
        if output_dir is None:
            output_dir = Path("results/plots")
        output_dir = Path(output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)
        
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(4, 1, figsize=(12, 10))
        
        # Plot states
        axes[0].plot(result.t, result.omega_top, 'b-', label='ω_top', linewidth=1)
        axes[0].plot(result.t, result.omega_bit, 'r--', label='ω_bit', linewidth=1)
        axes[0].set_ylabel('Angular velocity [rad/s]')
        axes[0].legend()
        axes[0].grid(True, alpha=0.3)
        
        # Torsional twist
        axes[1].plot(result.t, result.torsional_twist, 'g-', linewidth=1)
        axes[1].set_ylabel('Torsional twist [rad]')
        axes[1].grid(True, alpha=0.3)
        
        # Motor torque
        axes[2].plot(result.t, result.T_motor, 'b-', label='T_motor', linewidth=1)
        axes[2].set_ylabel('Motor torque [N·m]')
        axes[2].legend()
        axes[2].grid(True, alpha=0.3)
        
        # Friction torque
        axes[3].plot(result.t, result.T_friction, 'r-', label='T_friction', linewidth=1)
        axes[3].set_xlabel('Time [s]')
        axes[3].set_ylabel('Friction torque [N·m]')
        axes[3].legend()
        axes[3].grid(True, alpha=0.3)
        
        plt.suptitle(f'Drill-string Response: RPM={rpm}, WOB={wob} kN', fontsize=13, fontweight='bold')
        plt.tight_layout()
        
        plot_file = output_dir / f"simulation_rpm{rpm:.0f}_wob{wob:.0f}.png"
        plt.savefig(plot_file, dpi=150, bbox_inches='tight')
        print(f"\n[OK] Simulation complete")
        print(f"     Plot saved: {plot_file}")
        plt.close()
        
        return 0
    
    except Exception as e:
        print(f"[ERROR] {e}")
        import traceback
        traceback.print_exc()
        return 1


def cmd_modal(dof=2):
    """Run modal analysis."""
    print("\n" + "=" * 70)
    print(f"[INFO] Modal analysis (N-DOF={dof})")
    print("=" * 70 + "\n")
    
    try:
        from physics.model_ndof import make_uniform_ndof_config
        from analysis.modal import compute_modal_analysis, print_modal_summary
        
        config = make_uniform_ndof_config(dof, I_top=1000.0, I_bit=50.0, k_total=3000.0)
        result = compute_modal_analysis(config)
        print_modal_summary(result)
        
        return 0
    
    except Exception as e:
        print(f"[ERROR] {e}")
        return 1


def cmd_convergence():
    """Run modal convergence study."""
    print("\n" + "=" * 70)
    print("[INFO] Modal convergence study")
    print("=" * 70 + "\n")
    
    try:
        from experiments.modal_convergence import run_convergence_study
        run_convergence_study()
        return 0
    except Exception as e:
        print(f"[ERROR] {e}")
        return 1


def cmd_grid(grid_type="debug", workers=1):
    """Run grid experiment."""
    print("\n" + "=" * 70)
    print(f"[INFO] Grid experiment ({grid_type})")
    print("=" * 70 + "\n")
    
    try:
        from experiments.run_grid import (
            run_grid_experiment, create_debug_grid_config, create_production_grid_config
        )
        
        if grid_type == "debug":
            config = create_debug_grid_config()
        elif grid_type == "production":
            config = create_production_grid_config()
        else:
            print(f"[ERROR] Unknown grid type: {grid_type}")
            return 1
        
        run_grid_experiment(config, num_workers=workers)
        
        # Generate maps
        from analysis.plot_stability_maps import generate_maps_from_grid_csv
        csv_file = f"results/tables/grid_results_{grid_type}.csv"
        generate_maps_from_grid_csv(csv_file, grid_type)
        
        return 0
    
    except Exception as e:
        print(f"[ERROR] {e}")
        import traceback
        traceback.print_exc()
        return 1


def main():
    parser = argparse.ArgumentParser(
        description="Drill-string torsional dynamics simulator",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python run.py baseline                    # Physics verification
  python run.py sim --rpm 100 --wob 100     # Single simulation
  python run.py modal --dof 5               # Modal analysis
  python run.py convergence                 # Modal convergence study
  python run.py grid --type debug           # Debug grid (5×5)
  python run.py grid --type production --workers 4  # Full grid with 4 workers
        """
    )
    
    subparsers = parser.add_subparsers(dest='command', help='Command to run')
    
    # Baseline
    subparsers.add_parser('baseline', help='Physics baseline verification')
    
    # Simulate
    sim_parser = subparsers.add_parser('sim', help='Run single simulation')
    sim_parser.add_argument('--rpm', type=float, default=100.0, help='RPM setpoint')
    sim_parser.add_argument('--wob', type=float, default=100.0, help='Weight on bit [kN]')
    sim_parser.add_argument('--dof', type=int, default=2, help='Number of DOF')
    sim_parser.add_argument('--time', type=float, default=10.0, help='Simulation time [s]')
    sim_parser.add_argument('--dt-log', type=float, default=0.01, help='Logging interval [s]')
    sim_parser.add_argument('--solver', default='RK45', choices=['RK45', 'BDF', 'Radau'], help='Solver method')
    sim_parser.add_argument('--output', default='results/plots', help='Output directory for plots')
    
    # Modal
    modal_parser = subparsers.add_parser('modal', help='Modal analysis')
    modal_parser.add_argument('--dof', type=int, default=2, help='Number of DOF')
    
    # Convergence
    subparsers.add_parser('convergence', help='Modal convergence study')
    
    # Grid
    grid_parser = subparsers.add_parser('grid', help='Grid experiment')
    grid_parser.add_argument('--type', default='debug', choices=['debug', 'production'],
                            help='Grid type (debug=5×5, production=full)')
    grid_parser.add_argument('--workers', type=int, default=1, help='Parallel workers')
    
    args = parser.parse_args()
    
    if args.command == 'baseline':
        return cmd_baseline()
    elif args.command == 'sim':
        return cmd_simulate(args.rpm, args.wob, args.dof, args.time, args.dt_log, 
                           args.solver, args.output)
    elif args.command == 'modal':
        return cmd_modal(args.dof)
    elif args.command == 'convergence':
        return cmd_convergence()
    elif args.command == 'grid':
        return cmd_grid(args.type, args.workers)
    else:
        parser.print_help()
        return 1


if __name__ == "__main__":
    exit_code = main()
    sys.exit(exit_code)

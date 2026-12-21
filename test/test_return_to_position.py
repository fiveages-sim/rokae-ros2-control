"""Exercise the installed command's ROS protocol without connecting to an arm."""
from pathlib import Path
import runpy
import threading
from uuid import uuid4

from controller_manager_msgs.msg import ControllerState, HardwareComponentState, HardwareInterface
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
import pytest
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger

tool = runpy.run_path(str(Path(__file__).parents[1] / 'scripts' / 'return_to_position'))


@pytest.fixture
def rig(request):
    rclpy.init()
    ns = '/test_' + uuid4().hex
    server = rclpy.create_node('ar5_left_system', namespace=ns)
    right = rclpy.create_node('ar5_right_system', namespace=ns)
    other = [f'right_{i}/position' for i in range(7)]
    right.declare_parameter('ctrl_mode', 'JOINT_IMPEDANCE')
    client = rclpy.create_node('client', namespace=ns)
    joints = [f'joint_{i}/position' for i in range(7)]
    server.declare_parameter('ctrl_mode', 'CARTESIAN_IMPEDANCE')
    owner = ControllerState(
        name='shared', state='active', claimed_interfaces=joints + other + ['waist/position'],
        type='ocs2_wbc_controller/Ocs2WbcController')
    owners = [owner]
    if getattr(request, 'param', None) == 'split':
        owner.claimed_interfaces = joints
        owners.append(ControllerState(name='second', state='active', claimed_interfaces=other,
                                      type='ocs2_arm_controller/Ocs2ArmController'))
    events = []

    def components(request, response):
        arm = HardwareComponentState(name='ar5_left_system')
        arm.state.label = 'active'
        arm.command_interfaces = [HardwareInterface(name=j, is_available=True) for j in joints]
        arm.command_interfaces.insert(0, HardwareInterface(
            name='gripper/position', is_available=True))
        second = HardwareComponentState(name='ar5_right_system')
        second.state.label = 'active'
        second.command_interfaces = [HardwareInterface(name=j, is_available=True) for j in other]
        second.command_interfaces.extend(
            HardwareInterface(name=f'finger_{i}/position', is_available=True) for i in range(6))
        response.component = [second, arm]
        return response

    def controllers(request, response):
        response.controller = owners + [ControllerState(
            name='gripper', state='active', claimed_interfaces=['gripper/position'])]
        return response

    def switch(request, response):
        assert request.strictness == SwitchController.Request.STRICT
        names = request.activate_controllers + request.deactivate_controllers
        assert names == sorted(c.name for c in owners)
        for controller in owners:
            controller.state = 'active' if request.activate_controllers else 'inactive'
        events.append(owner.state)
        response.ok = True
        return response

    def ready(request, response):
        events.append(server.get_parameter('ctrl_mode').value)
        response.success = events.count('POSITION') >= 2
        return response

    server.create_service(ListHardwareComponents, 'cm/list_hardware_components', components)
    server.create_service(ListControllers, 'cm/list_controllers', controllers)
    server.create_service(SwitchController, 'cm/switch_controller', switch)
    server.create_service(Trigger, '~/position_ready', ready)

    def ready_right(request, response):
        events.append('right:' + right.get_parameter('ctrl_mode').value)
        response.success = True
        return response

    right.create_service(Trigger, '~/position_ready', ready_right)
    executor = SingleThreadedExecutor()
    executor.add_node(right)
    executor.add_node(server)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        def command(*flags):
            args = tool['parse_args'](['-c', ns + '/cm', *flags])
            return tool['ReturnToPosition'](client, *args)
        yield command, owner, events, right
    finally:
        executor.shutdown()
        thread.join()
        client.destroy_node()
        right.destroy_node()
        server.destroy_node()
        rclpy.shutdown()


def test_shared_controller_restarts_only_after_confirmation(rig):
    make, _, events, _ = rig
    command = make('--left')
    command.run()
    assert events == ['inactive', 'POSITION', 'POSITION', 'active', 'POSITION']
    command.run()
    assert events[-2:] == ['POSITION', 'POSITION']
    assert events.count('inactive') == 1


def test_partial_claim_refused_before_stop(rig):
    make, owner, events, _ = rig
    command = make('--left')
    owner.claimed_interfaces = ['joint_0/position']
    with pytest.raises(RuntimeError, match='all seven'):
        command.run()
    assert not events


def test_timeout_does_not_reactivate(rig, monkeypatch):
    make, owner, events, _ = rig
    command = make('--left')
    call = command.call

    def timeout(client, request, *args):
        if client == command.arms[0].ready:
            raise RuntimeError('Timed out')
        return call(client, request, *args)

    monkeypatch.setattr(command, 'call', timeout)
    with pytest.raises(RuntimeError, match='Timed out'):
        command.run()
    assert events == ['inactive']
    assert owner.state == 'inactive'


@pytest.mark.parametrize('flags', [(), ('--all',)])
def test_both_arms_restart_shared_controller_once(rig, flags):
    make, _, events, _ = rig
    make(*flags).run()
    assert events.count('inactive') == events.count('active') == 1
    before = events[:events.index('active')]
    assert before.count('POSITION') == 2
    assert 'right:POSITION' in before


def test_right_only(rig):
    make, _, events, _ = rig
    make('--right').run()
    assert events == ['inactive', 'right:POSITION', 'active', 'right:POSITION']


def test_one_side_rejected_no_restart(rig):
    make, owner, events, right = rig
    right.add_on_set_parameters_callback(
        lambda params: SetParametersResult(successful=False, reason='rejected'))
    with pytest.raises(RuntimeError, match='ar5_right_system: rejected'):
        make().run()
    assert events == ['inactive']
    assert owner.state == 'inactive'


def test_arguments():
    parse = tool['parse_args']
    assert parse([]) == parse(['--all'])
    assert parse(['--right'])[0] == ['/ar5_right_system']
    assert parse(['/custom'])[0] == ['/custom']
    with pytest.raises(SystemExit):
        parse(['--left', '--right'])
    with pytest.raises(SystemExit):
        parse(['--all', '/custom'])


@pytest.mark.parametrize('rig', ['split'], indirect=True)
def test_separate_controllers_in_one_request(rig):
    make, _, events, _ = rig
    make('--all').run()
    assert events.count('inactive') == events.count('active') == 1


def test_already_in_position_side_is_only_checked(rig):
    make, _, events, right = rig
    right.set_parameters([rclpy.parameter.Parameter('ctrl_mode', value='POSITION')])
    right.add_on_set_parameters_callback(
        lambda params: SetParametersResult(successful=False, reason='unexpected set'))
    make().run()
    assert events[0] == 'right:POSITION'
    assert events.count('inactive') == events.count('active') == 1


def test_ambiguous_tool_claim_refused_before_stop(rig):
    make, owner, events, _ = rig
    owner.claimed_interfaces.append('gripper/position')
    with pytest.raises(RuntimeError, match='all seven'):
        make('--left').run()
    assert not events


def test_wrong_hardware_component_refused_before_stop(rig, monkeypatch):
    make, _, events, _ = rig
    command = make('--left')
    call = command.call

    def rename(client, request, *args):
        response = call(client, request, *args)
        if client == command.hardware:
            response.component[-1].name = 'different_arm'
        return response

    monkeypatch.setattr(command, 'call', rename)
    with pytest.raises(RuntimeError, match='matching ACTIVE'):
        command.run()
    assert not events

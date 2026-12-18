# Nozzle cleaning plugin with configurable modes
#
# Copyright (C) 2023  Your Name <your.email@example.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging

DEFAULT_CLEAN_TEMP = 180
CLEAN_TEMP_OFFSET = 20

class NozzleCleaner:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.printer.register_event_handler("klippy:connect", self.handle_connect)
        self.name = config.get_name()
        self.clean_x_min = config.getfloat('clean_x_min')
        self.clean_x_max = config.getfloat('clean_x_max')
        self.clean_y_min = config.getfloat('clean_y_min')
        self.clean_y_max = config.getfloat('clean_y_max')

        self.run_x_min, self.run_x_max = self.clean_x_min, self.clean_x_max
        self.run_y_min, self.run_y_max = self.clean_y_min, self.clean_y_max

        xconfig = config.getsection('stepper_x')
        yconfig = config.getsection('stepper_y')
        self._x_range = (xconfig.getfloat('position_min'), xconfig.getfloat('position_max'))
        self._y_range = (yconfig.getfloat('position_min'), yconfig.getfloat('position_max'))
        self._adj_x = self._x_range
        self._adj_y = self._y_range

        self.clean_z_height = config.getfloat('clean_z_height', 2.0)
        self.clean_retract = config.getfloat('clean_retract', 10.0)
        self.retract_z_height = config.getfloat('retract_z_height', 20.0)
        self.move_speed = config.getfloat('move_speed', 6000.0)
        self.clean_speed = config.getfloat('clean_speed', 4000.0)
        self.nozzle_loops = config.getint('nozzle_loops', 2)
        self.nozzle_loop_x = config.getint('nozzle_loop_x', 20)
        self.nozzle_loop_y = config.getint('nozzle_loop_y', 30)

        # X passes advance in Y and Y passes advance in X, so each step must
        # be sized by the number of passes actually made along that axis.
        self.x_step = (self.run_x_max - self.run_x_min) / self.nozzle_loop_y
        self.y_step = (self.run_y_max - self.run_y_min) / self.nozzle_loop_x
        self.printer.add_object('nozzle_cleaner', self)
        self.gcode.register_command('CLEAN_NOZZLE', self.cmd_CLEAN_NOZZLE, desc=self.cmd_CLEAN_NOZZLE_help)
        self.gcode.register_command('SAVE_PRINT_TEMP', self.cmd_SAVE_PRINT_TEMP,
                                    desc=self.cmd_SAVE_PRINT_TEMP_help)

    def handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.extruders = []
        for i in range(99):
            section = 'extruder'
            if i > 0:
                section = f'extruder{i}'
            try:
                extruder = self.printer.lookup_object(section)
                self.extruders.append(extruder)
            except:
                break
        if not self.extruders:
            try:
                self.extruders.append(self.printer.lookup_object('extruder'))
            except:
                pass

    cmd_CLEAN_NOZZLE_help = ("Clean the nozzle with the stored cleaning "
                             "temperature of each nozzle")
    def cmd_CLEAN_NOZZLE(self, gcmd):
        try:
            self.apply_offset()

            target_extruder = gcmd.get('EXTRUDER', None)

            extruder_index = []
            if target_extruder is not None:
                for i, extruder in enumerate(self.extruders):
                    if extruder.get_name() == target_extruder:
                        extruder_index = [i]
                        break
                else:
                    raise gcmd.error(f"Extruder {target_extruder} not found")
            else:
                extruder_index = list(range(len(self.extruders)))
            
            temps = {}
            for i in extruder_index:
                temps[i] = self.get_clean_temp(self.extruders[i].get_name())
            self._set_temperatures(temps, wait=False)
            self._ensure_homed()
            self.clean_z_height += self.retract_z_height
            self._move_to_clean_position()
            self.clean_z_height -= self.retract_z_height
            self._set_temperatures(temps, wait=True)
            self.gcode.run_script_from_command(f'G90')
            
            for i in extruder_index:
                self.gcode.run_script_from_command(f'T{i} CHECKFILA False')
                self._move_to_clean_position()
                self.gcode.run_script_from_command(f'_CLIENT_LINEAR_MOVE E=-{self.clean_retract} F=300')
                self._turn_off_heaters(i)
                self._clean_nozzle()
                self._return_to_safe_position()
            
            self.gcode.run_script_from_command(f'T0 CHECKFILA False')
            
            if target_extruder:
                gcmd.respond_info(f"Extruder {target_extruder} cleaning completed")
            else:
                gcmd.respond_info(f"All nozzles cleaning completed")
        except Exception as e:
            logging.exception(f"Error during nozzle cleaning: {str(e)}")
            try:
                self._return_to_safe_position()
                self._turn_off_heaters()
            except:
                pass
            raise gcmd.error(f"Nozzle cleaning failed!")

    def apply_offset(self):
        save_variables = self.printer.lookup_object('save_variables').allVariables
        if 'camera_x_offset_val' in save_variables:
            self.run_x_min = self.clean_x_min + save_variables['camera_x_offset_val']
            self.run_x_max = self.clean_x_max + save_variables['camera_x_offset_val']

        if 'camera_y_offset_val' in save_variables:
            self.run_y_min = self.clean_y_min + save_variables['camera_y_offset_val']
            self.run_y_max = self.clean_y_max + save_variables['camera_y_offset_val']

    TEMP_VARS = {'extruder': 'nozzle1_clean_temp',
                 'extruder1': 'nozzle2_clean_temp'}

    cmd_SAVE_PRINT_TEMP_help = ("Store the cleaning temperature of each nozzle"
                                " as print temperature - %d" % CLEAN_TEMP_OFFSET)
    def cmd_SAVE_PRINT_TEMP(self, gcmd):
        for name, param in (('extruder', 'EXTRUDER'),
                            ('extruder1', 'EXTRUDER1')):
            print_temp = gcmd.get_float(param, 0.)
            if print_temp <= CLEAN_TEMP_OFFSET:
                continue
            clean_temp = int(print_temp - CLEAN_TEMP_OFFSET)
            var = self.TEMP_VARS[name]
            self.gcode.run_script_from_command(
                'SAVE_VARIABLE VARIABLE=%s VALUE=%d' % (var, clean_temp))
            gcmd.respond_info(
                "Cleaning temperature for %s: %d" % (name, clean_temp))

    def get_clean_temp(self, extruder_name='extruder'):
        # Last print temperature of that nozzle minus the cleaning offset;
        # falls back to the built-in default when nothing was recorded yet.
        var = self.TEMP_VARS.get(extruder_name, 'nozzle1_clean_temp')
        try:
            save_variables = self.printer.lookup_object('save_variables').allVariables
            if var in save_variables:
                return max(0, int(save_variables[var]))
        except Exception:
            logging.exception("nozzle_cleaner: unable to read saved %s", var)
        return DEFAULT_CLEAN_TEMP

    def _ensure_homed(self):
        curtime = self.printer.get_reactor().monotonic()
        kin_status = self.toolhead.get_status(curtime)
        if self.toolhead.extruder.get_name() != 'extruder':
            self.gcode.run_script_from_command('T0 CHECKFILA False')
        self._clamp_run_area()
        if ('x' not in kin_status['reliable_axes']):
            self.gcode.run_script_from_command('G28 X')
        if ('y' not in kin_status['reliable_axes']):
            self.gcode.run_script_from_command('G28 Y')
        if ('z' not in kin_status['reliable_axes']):
            self._clamp_run_area()
            off_x, off_y = self._active_offset()
            safe_z_home = self.printer.lookup_object('safe_z_home')
            self.toolhead.manual_move(
                [self.run_x_min + off_x, self.run_y_min + off_y + 100],
                self.move_speed)
            g28_gcmd = self.gcode.create_gcode_command("G28", "G28", {'Z': '0'})
            safe_z_home.prev_G28(g28_gcmd)

    def _set_temperatures(self, temps, wait=True):
        for i, temp in temps.items():
            self.gcode.run_script_from_command(f' M104 T{i} S{temp}')
        if wait:
            for i, temp in temps.items():
                self.gcode.run_script_from_command(f' M109 T{i} S{temp}')

    def _active_offset(self):
        gcm = self.printer.lookup_object('gcode_move', None)
        if gcm is None:
            return 0., 0.
        origin = gcm.get_status(
            self.printer.get_reactor().monotonic())['homing_origin']
        return origin.x, origin.y

    def _clamp_run_area(self):
        # G-code position + tool offset = carriage position, so limit the
        # G-code range by the active tool offset, not the raw axis range.
        off_x, off_y = self._active_offset()
        self._adj_x = (self._x_range[0] - off_x,
                       self._x_range[1] - off_x)
        self._adj_y = (self._y_range[0] - off_y,
                       self._y_range[1] - off_y)
        self.run_x_min = max(self._adj_x[0], min(self.run_x_min, self._adj_x[1]))
        self.run_x_max = max(self._adj_x[0], min(self.run_x_max, self._adj_x[1]))
        self.run_y_min = max(self._adj_y[0], min(self.run_y_min, self._adj_y[1]))
        self.run_y_max = max(self._adj_y[0], min(self.run_y_max, self._adj_y[1]))
        if self.run_x_min > self.run_x_max:
            self.run_x_min = self.run_x_max
        if self.run_y_min > self.run_y_max:
            self.run_y_min = self.run_y_max
        self.x_step = (self.run_x_max - self.run_x_min) / self.nozzle_loop_y
        self.y_step = (self.run_y_max - self.run_y_min) / self.nozzle_loop_x
        return off_x, off_y

    def _check_move_position(self, x, y):
        x = max(self._adj_x[0], min(x, self._adj_x[1]))
        y = max(self._adj_y[0], min(y, self._adj_y[1]))
        return x, y

    def _move_to_clean_position(self):
        self._clamp_run_area()
        x_coord, y_coord = self._check_move_position(self.run_x_min, self.run_y_max)
        script = f'G90\n'
        script += f'G0 Z{self.retract_z_height} F{self.move_speed}\n'
        script += f'G0 X{x_coord} Y{y_coord} F{self.move_speed}\n'
        script += f'G0 Z{self.clean_z_height} F{self.clean_speed}'
        self.gcode.run_script_from_command(script)
        self.toolhead.wait_moves()

    def _clean_nozzle(self):
        self._clamp_run_area()
        gcode_commands = []
        for i in range(self.nozzle_loops):
            current_y = self.run_y_max
            current_step = self.y_step
            for i in range(self.nozzle_loop_x):
                current_y += current_step
                if current_y < self.run_y_min or current_y > self.run_y_max:
                    current_step = -current_step
                    current_y += 2 * current_step
                x_coord = self.run_x_max if i % 2 == 0 else self.run_x_min
                original_x, original_y = x_coord, current_y
                x_coord, current_y = self._check_move_position(x_coord, current_y)
                if x_coord != original_x or current_y != original_y:
                    break
                if i % 2 == 0:
                    gcode_commands.append(f'G1 X{x_coord} Y{current_y} F{self.clean_speed}')
                else:
                    gcode_commands.append(f'G1 X{x_coord} Y{current_y} F{self.clean_speed}')
            x_coord, y_coord = self._check_move_position(self.run_x_min, self.run_y_max)
            gcode_commands.append(f'G0 X{x_coord} Y{y_coord} F{self.move_speed}')
            current_x = self.run_x_min
            for i in range(self.nozzle_loop_y):
                current_x += self.x_step
                if current_x > self.run_x_max:
                    break
                y_coord = self.run_y_min if i % 2 == 0 else self.run_y_max
                original_x, original_y = current_x, y_coord
                current_x, y_coord = self._check_move_position(current_x, y_coord)
                if current_x != original_x or y_coord != original_y:
                    break
                if i % 2 == 0:
                    gcode_commands.append(f'G1 X{current_x} Y{y_coord} F{self.clean_speed}')
                else:
                    gcode_commands.append(f'G1 X{current_x} Y{y_coord} F{self.clean_speed}')
        self.gcode.run_script_from_command('\n'.join(gcode_commands))
        self.toolhead.wait_moves()

    def _return_to_safe_position(self):
        self.gcode.run_script_from_command(f'G0 Z{self.retract_z_height} F{self.move_speed}')
        self.toolhead.wait_moves()

    def _turn_off_heaters(self, extruder_index=None):
        if extruder_index is not None:
            self.gcode.run_script_from_command(f'M104 T{extruder_index} S0')
        else:
            for i, _ in enumerate(self.extruders):
                self.gcode.run_script_from_command(f'M104 T{i} S0')

def load_config(config):
    return NozzleCleaner(config)


// Turns the CAD names into plain ones. Parts with the same plain name share one place and one label.
const RULES = {
  scara: [
    [/^(Drive_Shaft|Gear_Pin_R|Jaw_Link_Pin_.|Jaw_Pin_.|Link_Pin_.)_Clip$/, 'Gripper pin clip'], [/^(Gear_Pin_R|Jaw_Link_Pin_.|Jaw_Pin_.|Link_Pin_.)$/, 'Gripper pin'],
    [/^(Gear|Link)_Spacer_.$/, 'Gripper spacer'], [/^Gear_Arm_.$/, 'Gear arm'], [/^Side_Link_.$/, 'Side link'], [/^Jaw_Pad_.$/, 'Rubber jaw pad'], [/^Jaw_.$/, 'Jaw'],
    [/^Pad_._Screw.*/, 'Jaw pad screw'], [/^Drive_Shaft$/, 'Gripper drive shaft'], [/^Gear_Grub_Screw$/, 'Gear grub screw'], [/^Servo_Screw.*/, 'Servo screw'],
    [/^Gland_.*_Grub$/, 'Cable gland grub screw'], [/^Gland_.*/, 'Cable gland'], [/^LM8UU_Circlip.*/, 'Guide bearing circlip'], [/^LM8UU$/, 'Guide bearing (LM8UU)'], [/^LM16UU$/, 'Shaft bearing (LM16UU)'],
    [/^Quill_Shaft$/, 'Up and down shaft'], [/^T8_Nut$/, 'Lead screw nut'], [/^Nut_Screw.*/, 'Lead screw nut screw'], [/^Lamp_Nut$/, 'Lamp nut'], [/^Z_Guide_Rod$/, 'Guide rod'], [/^Collar_Grub_Screw$/, 'Collar grub screw'],
    [/^Guide_Rod_(Top_)?Screw$/, 'Guide rod screw'], [/^Z_Collar$/, 'Shaft bearing housing'], [/^J1_Bearing.*/, 'Shoulder bearing'], [/^J2_Bearing.*/, 'Elbow bearing'], [/^J2_Spacer.*/, 'Elbow spacer'], [/^J2_Circlip.*/, 'Elbow circlip'],
    [/^Retaining_Screw.*/, 'Retaining ring screw'], [/^Housing_Screw.*/, 'Bearing housing screw'], [/^Flange_Screw.*/, 'Column flange screw'], [/^Panel_Screw.*/, 'Connector panel screw'], [/^Cover_Screw.*/, 'Access cover screw'], [/^Duct_Screw.*/, 'Cable duct screw'], [/^Seal_Screw.*/, 'Shaft seal screw'],
    [/^Link_1$/, 'Link 1'], [/^Link_2$/, 'Link 2'], [/^J1_/, 'Shoulder_'], [/^J2_/, 'Elbow_'], [/^Z_/, 'Lift_'], [/^Hood$/, 'Link 2 cover'], [/^Hood_Screw.*/, 'Link 2 cover screw'],
  ],
  robot: [
    [/^(Index|Middle|Ring|Little)_([123])_Bone$/, 'Finger bone $2'], [/^(Index|Middle|Ring|Little)_\d_Bearing.*/, 'Finger joint bearing'], [/^(Index|Middle|Ring|Little)_\d_Pin$/, 'Finger joint pin'], [/^(Index|Middle|Ring|Little)_\d_Clip$/, 'Finger joint clip'],
    [/^Thumb_([123])_Bone$/, 'Thumb bone $1'], [/^Thumb_\d_Bearing.*/, 'Thumb joint bearing'], [/^Thumb_\d_Pin$/, 'Thumb joint pin'], [/^Thumb_\d_Clip$/, 'Thumb joint clip'],
    [/^\w+_Fingertip$/, 'Rubber fingertip'], [/^\w+_Fingertip_Screw$/, 'Fingertip screw'], [/^\w+_Flexor_Anchor$/, 'Closing cord anchor screw'], [/^(Index|Middle|Ring|Little|Thumb)_Return_Anchor$/, 'Opening cord anchor screw'], [/^\w+_Return_Root$/, 'Opening cord root screw'],
    [/^\w+_Pulley$/, 'Cord pulley'], [/^\w+_Pulley_Screw$/, 'Cord pulley screw'], [/^Thumb_Return_Crimp$/, 'Opening cord crimp'], [/^Tendon_.*/, 'Closing cord'], [/^Return_.*/, 'Opening cord'], [/^Eyelet_.*/, 'Cord eyelet'],
    [/^Spool_.*_Drum$/, 'Cord spool'], [/^Spool_.*_Grub$/, 'Cord spool grub screw'], [/^Motor_(Index|Middle|Ring|Little|Thumb|Thumb_turn)$/, 'Finger motor'], [/^Motor_(Index|Middle|Ring|Little|Thumb|Thumb_turn)_Screw.*/, 'Finger motor screw'],
    [/^Motor_Clamp.*/, 'Finger motor clamp'], [/^Motor_Shell$/, 'Hand motor cover'], [/^Shell_Screw.*/, 'Hand motor cover screw'], [/^Pillar_(Lower|Upper).*/, 'Hand motor pillar'], [/^Pillar_Stud.*/, 'Pillar stud'], [/^Pillar_Screw.*/, 'Pillar screw'], [/^Neck_Pillar.*/, 'Hand neck pillar'], [/^Neck_Screw.*/, 'Hand neck screw'],
    [/^Forearm_(Lower_Plate|Shelf|Top_Plate)$/, (m, a) => 'Hand motor ' + a.toLowerCase().replace('_', ' ')], [/^Guide_Grub.*/, 'Cable guide grub screw'], [/^Hand_Screw.*/, 'Hand fixing screw'], [/^Upper_Clamp_Screw.*/, 'Motor clamp screw'],
    [/^(Shoulder|Elbow|Wrist)_Bearing.*/, '$1 bearing'], [/^(Shoulder|Elbow|Wrist)_Circlip.*/, '$1 circlip'], [/^(Shoulder|Elbow|Wrist)_Motor_Cup$/, '$1 motor housing'], [/^(Shoulder|Elbow|Wrist)_Cup_Screw.*/, '$1 motor housing screw'], [/^(Shoulder|Elbow|Wrist)_Lid_Screw.*/, '$1 motor lid screw'], [/^(Shoulder|Elbow|Wrist)_Cap_Screw.*/, '$1 end cap screw'],
    [/^Back_Plate$/, 'Hand back plate'], [/^Back_Panel$/, 'Hand back cover'], [/^Back_Screw.*/, 'Hand back plate screw'], [/^Panel_Screw.*/, 'Hand back cover screw'], [/^Palm_Frame$/, 'Palm'],
    [/^Yoke_Screw.*/, 'Wrist yoke screw'], [/^Foot$/, 'Base foot'], [/^Foot_Screw.*/, 'Base foot screw'], [/^Turret$/, 'Turning base'], [/^Turret_Screw.*/, 'Turning base screw'], [/^Wrist_Adapter$/, 'Hand adapter'], [/^Turn_/, 'Base_'], [/^Roll_/, 'Forearm roll_'],
  ],
};
export function plain(arm, name) {
  name = name.replace(/_Spacer_(Inner|Outer)$/, (m, a) => '_' + a + '_Spacer');
  let s = name;
  for (const [re, to] of RULES[arm]) if (re.test(s)) { s = s.replace(re, to); break; }
  s = s.replace(/_\d+$/, '').replace(/_(Upper|Lower)$/, '').replace(/Grub$/, 'grub screw').replace(/_/g, ' ');
  s = s.replace(/coupling grub screw$/i, 'coupling grub').replace(/^Forearm roll coupling grub$/i, 'Forearm coupling grub');
  s = s[0] + s.slice(1).replace(/\b[A-Z][a-z]/g, (c) => c.toLowerCase());
  return s;
}
// left to right, top to bottom: from the table up to the tip
const ORDER = {
  scara: [/^(Table|Base|Column|Access|Cable duct|Connector|Power)/, /^(Shoulder|Retaining|Bearing housing|Link 1|Cable)/, /^Elbow/, /^(Link 2|Status|Lamp)/, /^(Lift|Lead|Collar|Guide|Shaft|Bridge|Up and)/, /./],
  robot: [/^(Table|Base|Turning)/, /^Shoulder/, /^Upper arm/, /^Elbow/, /^Forearm/, /^Wrist/, /^(Hand (motor|neck|adapter|fixing)|Finger motor|Motor clamp|Pillar|Board|Control|Cable|Cord (spool|eyelet))/, /^(Palm|Hand|Cord|Closing|Opening)/, /./],
};
export const section = (arm, label) => ORDER[arm].findIndex((r) => r.test(label));
export const isSmall = (label) => /screw|grub|bolt|washer|clip|key|pin\b|nut|stud|crimp|spacer/i.test(label);
// The important parts: only these get a name on the page. [plain name, words shown]
const MAIN = {
  scara: [['Base plate'], ['Column'], ['Shoulder motor'], ['Shoulder gearbox'], ['Shoulder bearing'], ['Link 1'], ['Elbow motor'], ['Elbow gearbox'], ['Elbow bearing'], ['Link 2'], ['Link 2 cover'], ['Lift motor'], ['Lead screw'], ['Up and down shaft'], ['Gripper servo', 'Gripper motor'], ['Jaw', 'Gripper jaws'], ['Cable hose']],
  robot: [['Base foot'], ['Base drum'], ['Base motor'], ['Turning base'], ['Shoulder motor'], ['Upper arm'], ['Elbow motor'], ['Forearm tube', 'Forearm'], ['Forearm roll motor'], ['Wrist motor'], ['Wrist yoke'], ['Finger motor', 'Finger motors'], ['Control board'], ['Palm'], ['Finger bone 1', 'Finger bones'], ['Finger bone 2', 'Finger bones'], ['Finger bone 3', 'Finger bones'], ['Thumb bone 1', 'Thumb bones'], ['Thumb bone 2', 'Thumb bones'], ['Thumb bone 3', 'Thumb bones'], ['Rubber fingertip', 'Fingertips'], ['Closing cord', 'Finger cords']],
};
export const important = (arm, name) => { const m = MAIN[arm].find(([n]) => n === plain(arm, name)); return m ? m[1] || m[0] : null; };

--  Copyright 2026 Intelligent Robotics Lab
--
--  Licensed under the Apache License, Version 2.0 (the "License");
--  you may not use this file except in compliance with the License.
--  You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
--  Unless required by applicable law or agreed to in writing, software
--  distributed under the License is distributed on an "AS IS" BASIS,
--  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
--  See the License for the specific language governing permissions and
--  limitations under the License.

--  A component that asks where a frame is: `ros2 run crom_examples tf_listener_ada`.
--
--  Twice per second it says where `moon` is in `world` right now (two other frames can be
--  given: `tf_listener_ada map base_link`). "Right now" is always a little ahead of the last
--  transform that was told: the answer is then where the frame would be by going on at the
--  speed it had, and it is said so. A lookup never waits: when the transform is not there,
--  the step says why and asks again in its next cycle.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Strings.Unbounded;
with Ada.Text_IO;
with Interfaces;
with Crom;
with Crom.Tf;

procedure Tf_Listener is

   use Ada.Strings.Unbounded;

   --  The frames given, those that are not options.
   function Frame (N : Positive; Default : String) return String is
      Seen : Natural := 0;
   begin
      for K in 1 .. Ada.Command_Line.Argument_Count loop
         declare
            A : constant String := Ada.Command_Line.Argument (K);
         begin
            if A'Length > 0 and then A (A'First) /= '-' then
               Seen := Seen + 1;
               if Seen = N then
                  return A;
               end if;
            end if;
         end;
      end loop;
      return Default;
   end Frame;

   function Fixed_2 (Value : Long_Float) return String is
      Text : String (1 .. 40);
   begin
      Ada.Long_Float_Text_IO.Put (Text, Value, Aft => 2, Exp => 0);
      return Ada.Strings.Fixed.Trim (Text, Ada.Strings.Left);
   end Fixed_2;

   Target    : constant Unbounded_String := To_Unbounded_String (Frame (1, "world"));
   Source    : constant Unbounded_String := To_Unbounded_String (Frame (2, "moon"));
   Component : Crom.Component;
   Frames    : Crom.Tf.Buffer;

   procedure Step (Cycle : in out Crom.Cycle) is
      Found : Crom.Tf.Stamped_Transform;
      Known : Boolean;
      Head  : constant String :=
        "Cycle " & Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (Crom.Number (Cycle)), Ada.Strings.Left) & ": ";
   begin
      Crom.Tf.Lookup (Frames, To_String (Target), To_String (Source), Crom.Now (Cycle), Found, Known);
      if Known then
         declare
            At_Place : Crom.Tf.Vector3 renames Found.Value.Translation;
         begin
            Ada.Text_IO.Put_Line
              (Head & To_String (Source) & " is at (" & Fixed_2 (At_Place.X) & ", " & Fixed_2 (At_Place.Y) & ", "
               & Fixed_2 (At_Place.Z) & ") in " & To_String (Target) & ", turned "
               & Fixed_2 (Crom.Tf.Yaw (Found.Value)) & " rad"
               & (if Found.Extrapolated then " (a little ahead of what was told)" else ""));
         end;
      else
         Ada.Text_IO.Put_Line (Head & "not known yet: " & Crom.Tf.Why (Frames));
      end if;
      Ada.Text_IO.Flush;
   end Step;

   procedure Run is new Crom.Run_Alone (Step);

   Report : Crom.Run_Report;

begin
   Crom.Init;
   Crom.Create (Component, "tf_listener");
   Crom.Tf.Create (Frames, Component);
   Run (Component, Crom.Hz (2.0), Report);
exception
   when E : others =>
      Ada.Text_IO.Put_Line (Ada.Text_IO.Standard_Error, "tf_listener: " & Ada.Exceptions.Exception_Message (E));
      Ada.Command_Line.Set_Exit_Status (1);
end Tf_Listener;

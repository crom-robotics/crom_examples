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


--  A component written as a type derived from Crom.Component, with code for its life
--  cycle: `ros2 run crom_examples inheritance_lifecycle_ada`.
--
--  The same as inheritance_ada, and its handler of transitions starts x again from 0.0
--  each time the component becomes active. In Ada the code of the transitions goes with
--  a run of activities: the step is the activity `main` (/my_crom_node:main in crom ps).
--  It starts active; to see it again:
--
--      crom lifecycle set /my_crom_node deactivate
--      crom lifecycle set /my_crom_node activate
--
--      inheritance_lifecycle_ada          until Ctrl-C
--      inheritance_lifecycle_ada 50       stop after 50 cycles
--
--  No step is in progress while a transition is made: x needs no lock.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Long_Float_Text_IO;
with Ada.Strings.Fixed;
with Ada.Text_IO;
with Crom.Activities;
with Interfaces;

procedure Inheritance_Lifecycle is

   use type Interfaces.Unsigned_64;

   function Image (N : Interfaces.Unsigned_64) return String is
     (Ada.Strings.Fixed.Trim (Interfaces.Unsigned_64'Image (N), Ada.Strings.Left));

   function Image (X : Long_Float) return String is
      Text : String (1 .. 32);
   begin
      Ada.Long_Float_Text_IO.Put (Text, X, Aft => 1, Exp => 0);
      return Ada.Strings.Fixed.Trim (Text, Ada.Strings.Left);
   end Image;

   --  The type and its methods (in a package, so that they are its primitives).
   package My_Crom_Nodes is

      type My_Crom_Node;

      --  Its step and its transitions: parts of the node that call its methods.
      type Main_Step (Node : not null access My_Crom_Node) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Main_Step; C : in out Crom.Cycle);

      type Transitions (Node : not null access My_Crom_Node) is new Crom.Transition_Handler with null record;
      overriding function On_Transition (H : in out Transitions; T : Crom.Transition) return Boolean;

      type My_Crom_Node is new Crom.Component with record
         X        : Long_Float := 1.0;
         Stepping : aliased Main_Step (My_Crom_Node'Access);
         Changing : aliased Transitions (My_Crom_Node'Access);
      end record;

      procedure Step (Node : in out My_Crom_Node; C : in out Crom.Cycle);
      function On_Transition (Node : in out My_Crom_Node; T : Crom.Transition) return Boolean;

   end My_Crom_Nodes;

   package body My_Crom_Nodes is

      procedure Step (Node : in out My_Crom_Node; C : in out Crom.Cycle) is
      begin
         Node.X := Node.X + 1.0;
         if Crom.Number (C) mod 10 = 0 then
            Node.Log_Info ("cycle " & Image (Crom.Number (C)) & ", x = " & Image (Node.X));
         end if;
      end Step;

      function On_Transition (Node : in out My_Crom_Node; T : Crom.Transition) return Boolean is
         use type Crom.Transition;
      begin
         if T = Crom.Activate then
            Node.X := 0.0;
            Node.Log_Info ("active: x = 0.0");
         end if;
         return True;
      end On_Transition;

      overriding procedure On_Step (H : in out Main_Step; C : in out Crom.Cycle) is
      begin
         Step (H.Node.all, C);
      end On_Step;

      overriding function On_Transition (H : in out Transitions; T : Crom.Transition) return Boolean is
        (On_Transition (H.Node.all, T));

   end My_Crom_Nodes;

   use My_Crom_Nodes;

   Node    : My_Crom_Node;
   Cycles  : Natural := 0;
   None    : Crom.Activities.Port_Set;
   Main    : aliased Crom.Activities.Activity;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   if Ada.Command_Line.Argument_Count > 0 then
      begin
         Cycles := Natural'Value (Ada.Command_Line.Argument (1));
      exception
         when Constraint_Error => null;
      end;
   end if;
   Node.Create ("my_crom_node");
   Main.Create (Node, "main", (Period => 0.1, Max_Cycles => Cycles, others => <>), None, Node.Stepping'Access);
   Crom.Activities.Run
     (Node, (1 => Main'Unchecked_Access), Crom.Activities.No_Sequences, Reports,
      On_Transition => Node.Changing'Access);
   Ada.Text_IO.Put_Line (Image (Reports (1).Steps) & " steps, " & Image (Reports (1).Deadline_Misses) & " late");
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "inheritance_lifecycle: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Inheritance_Lifecycle;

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


--  The ROS 2 demo service server, as a type derived from Crom.Component:
--  `ros2 run crom_examples add_two_ints_server_class_ada`.
--
--  Answers /add_two_ints (example_interfaces/srv/AddTwoInts). Its activity has no clock: it
--  runs as soon as it is asked (D-161), and its task sleeps in between.

with Ada.Command_Line;
with Ada.Exceptions;
with Ada.Text_IO;
with Ada.Unchecked_Conversion;
with Crom.Activities;
with Example_Interfaces.AddTwoInts_Request;
with Example_Interfaces.AddTwoInts_Response;
with Example_Interfaces.AddTwoInts_Service;
with Interfaces;

procedure Add_Two_Ints_Server_Class is

   package Request renames Example_Interfaces.AddTwoInts_Request;
   package Response renames Example_Interfaces.AddTwoInts_Response;
   package Adders renames Example_Interfaces.AddTwoInts_Service;

   function To_Unsigned is new Ada.Unchecked_Conversion (Interfaces.Integer_64, Interfaces.Unsigned_64);
   function To_Signed is new Ada.Unchecked_Conversion (Interfaces.Unsigned_64, Interfaces.Integer_64);

   package Servers is

      type Adder;

      type Answer_Step (Node : not null access Adder) is new Crom.Activities.Step_Handler with null record;
      overriding procedure On_Step (H : in out Answer_Step; C : in out Crom.Cycle);

      type Adder is new Crom.Component with record
         Service   : Adders.Server;
         Answering : aliased Answer_Step (Adder'Access);
         Answer    : Crom.Activities.Activity;
      end record;

      procedure Create (Node : in out Adder);

   end Servers;

   package body Servers is

      procedure Create (Node : in out Adder) is
         Ports : Crom.Activities.Port_Set;
      begin
         Node.Create ("add_two_ints_server");
         Adders.Serve (Node.Service, Node, "/add_two_ints");
         Crom.Activities.Own (Ports, Node.Service);
         Node.Answer.Create (Node, "answer", Crom.On_Request, Ports, Node.Answering'Access);
         Node.Log_Info ("Ready to add two ints");
      end Create;

      overriding procedure On_Step (H : in out Answer_Step; C : in out Crom.Cycle) is
         pragma Unreferenced (C);

         function Add (R : Request.Message) return Response.Message is
            use type Interfaces.Unsigned_64;
         begin
            H.Node.Log_Info
              ("Incoming request a: " & Interfaces.Integer_64'Image (R.a) & " b: " & Interfaces.Integer_64'Image (R.b));
            --  The sum of two 64-bit numbers, wrapping as it does everywhere else.
            return (sum => To_Signed (To_Unsigned (R.a) + To_Unsigned (R.b)));
         end Add;

         procedure Answer_All is new Adders.Answer_All (Add);
      begin
         Answer_All (H.Node.Service);
      end On_Step;

   end Servers;

   Node    : Servers.Adder;
   Reports : Crom.Activities.Report_List (1 .. 1);
begin
   Crom.Init;
   Servers.Create (Node);
   Crom.Activities.Run (Node, Reports);
exception
   when Error : others =>
      Ada.Text_IO.Put_Line
        (Ada.Text_IO.Standard_Error, "add_two_ints_server_class: " & Ada.Exceptions.Exception_Message (Error));
      Ada.Command_Line.Set_Exit_Status (1);
end Add_Two_Ints_Server_Class;

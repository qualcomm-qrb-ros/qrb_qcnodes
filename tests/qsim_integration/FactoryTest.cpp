// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "QC/Node/Ifs/QCNodeFactory.hpp"
#include "QC/Node/QsimAdapter.hpp"
#include <iostream>
int main()
{
    std::unique_ptr<QC::QCNodeIfs> node;
    if ( QC::Node::QCNodeFactory::CreateNode( QC::QC_NODE_TYPE_CUSTOM_7, node ) !=
                 QC::QC_STATUS_OK ||
         !node )
        return 1;
    if ( node->GetState() != QC::QC_OBJECT_STATE_INITIAL ) return 2;
    std::string options;
    if ( node->GetConfigurationIfs().GetOptions( options ) != QC::QC_STATUS_OK ||
         options.find( "JointCommand" ) == std::string::npos )
        return 3;
    std::cout << "Production OBJECT linkage and QCNodeFactory registration: PASS\n";
}
